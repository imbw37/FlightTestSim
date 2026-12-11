#include <doctest/doctest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/gravity.hpp"
#include "fts/orbit_mission.hpp"
#include "fts/sim/playback.hpp"
#include "fts/time_frames.hpp"

using namespace fts;
using namespace fts::sim;

namespace {

const std::string kData = FTS_DATA_DIR;

double distance(const Vec3& a, const Vec3& b) { return norm(a - b); }

// 500 km circular-ish LEO at 51.6 deg.
State6 leo_state() {
  return elements_to_rv({c::WGS84_A + 500e3, 0.001, 51.6 * c::DEG, 0.3, 0.2, 0.1}, c::GM_EARTH);
}

// A flight that did not reach orbit and whose orbit run ended at once (Review Focus 2): 12 s of
// ascent samples, one orbit snapshot at the end of the flight, end_time = that time.
MissionResult single_snapshot_result() {
  MissionResult r;
  for (int i = 0; i <= 120; ++i) {
    AscentSample a;
    a.t = 0.1 * i;
    a.r = {c::WGS84_A + 2.0 * i, 0, 0};
    a.v = {20, 465, 0};
    r.ascent.push_back(a);
  }
  const double t_end = r.ascent.back().t;
  r.events = {{0, "이륙"}, {t_end, "비행 종료(궤도 미달)"}, {t_end, "재진입"}};
  r.insertion.sep_time = t_end;
  r.orbit.snapshots = {{t_end, {r.ascent.back().r, r.ascent.back().v}}};
  r.orbit.reentered = true;
  r.orbit.end_time = t_end;
  r.sun_dir = {{0, {1, 0, 0}}, {t_end, {1, 0, 0}}};
  return r;
}

}  // namespace

TEST_CASE("find_index basic") {
  const std::vector<double> times{0, 1, 2};
  CHECK(find_index(times, 1.5) == 1);
  CHECK(find_index(times, -1) == 0);
  CHECK(find_index(times, 5) == 2);
  CHECK(find_index(times, 1.0) == 1);  // at an element's time: that element
  CHECK(find_index(std::vector<double>{}, 3.0) == 0);
}

TEST_CASE("timeline lookup over a million snapshots") {
  // 20 years every 600 s (Review Focus 3), the last one at a reentry between two intervals.
  constexpr std::size_t kSnapshots = 1'050'000, kLookups = 100'000;
  std::vector<Snapshot> snapshots;
  std::vector<double> times;
  snapshots.reserve(kSnapshots);
  times.reserve(kSnapshots);
  for (std::size_t i = 0; i < kSnapshots; ++i) {
    const double t = 512.3 + 600.0 * static_cast<double>(i);
    snapshots.push_back({t, {}});
    times.push_back(t);
  }
  snapshots.back().t = times.back() = times[kSnapshots - 2] + 123.4;

  std::mt19937_64 rng(20261208);
  std::uniform_real_distribution<double> pick(times.front() - 1000, times.back() + 1000);
  std::vector<double> queries(kLookups);
  for (double& q : queries) q = pick(rng);
  queries[0] = times.front();  // exactly at snapshot times
  queries[1] = times.back();
  queries[2] = times[kSnapshots / 2];
  queries[3] = times.front() - 1;  // before the first

  // Only the lookups are timed (the screen does one per frame).
  std::vector<std::size_t> got(kLookups);
  const auto start = std::chrono::steady_clock::now();
  for (std::size_t k = 0; k < kLookups; ++k) got[k] = find_index(snapshots, queries[k]);
  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

  // Linear search as the reference: one forward sweep over the queries in time order.
  std::vector<std::size_t> order(kLookups);
  std::iota(order.begin(), order.end(), std::size_t{0});
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return queries[a] < queries[b]; });
  std::vector<std::size_t> expected(kLookups);
  std::size_t i = 0;
  for (std::size_t k : order) {
    while (i + 1 < times.size() && times[i + 1] <= queries[k]) ++i;
    expected[k] = i;
  }
  std::size_t mismatches = 0, mismatches_times = 0;
  for (std::size_t k = 0; k < kLookups; ++k) {
    mismatches += got[k] != expected[k];
    mismatches_times += find_index(times, queries[k]) != expected[k];
  }
  CHECK(mismatches == 0);
  CHECK(mismatches_times == 0);
  CHECK(expected[0] == 0);
  CHECK(expected[1] == kSnapshots - 1);
  CHECK(expected[2] == kSnapshots / 2);
  CHECK(expected[3] == 0);

  // 0.2 s for 100,000 lookups in an optimised build (NDEBUG: Release, RelWithDebInfo); a
  // Debug build (MSVC checked iterators, no inlining) gets ten times that so that the check
  // stays meaningful there without failing on a slow runner.
#ifdef NDEBUG
  constexpr double kBound = 0.2;
#else
  constexpr double kBound = 2.0;
#endif
  MESSAGE(kLookups << " lookups in " << kSnapshots << " snapshots: " << elapsed << " s (bound " << kBound << " s)");
  CHECK(elapsed < kBound);
}

TEST_CASE("orbit_state_at matches snapshot") {
  // Snapshots of the full force model (run_orbit, 2 x 600 s from a separation at t = 400 s).
  const GravityField gravity = GravityField::load_gfc(kData + "/gravity/EGM2008_120.gfc", 36);
  OrbitScenario sc;
  sc.initial = leo_state();
  sc.t0 = 400;
  sc.epoch = make_world_epoch({3, 21, 12.0, 127.0 * c::DEG});
  sc.sat = {0.022, 0.013};
  sc.max_days = 1200.0 / c::DAY;
  const OrbitResult o = run_orbit(sc, gravity);
  REQUIRE(o.snapshots.size() == 3);

  for (const Snapshot& s : o.snapshots) {
    CHECK(distance(orbit_state_at(o, s.t).r, s.s.r) < 1e-6);
    CHECK(distance(orbit_state_at(o, s.t).v, s.s.v) < 1e-9);
  }
  // 600 s of two-body motion from the first snapshot against the next snapshot (J2 and drag
  // left out: a few km in LEO).
  const State6 ahead = orbit_state_at(o, o.snapshots[1].t - 1e-6);
  const double err = distance(ahead.r, o.snapshots[1].s.r);
  MESSAGE("two-body 600 s vs. the next snapshot: " << err << " m");
  CHECK(err < 5e3);
  CHECK(err > 1.0);  // it is the propagation from the first snapshot, not the next snapshot
  // half way: on the two-body orbit of the first snapshot
  const State6 mid = orbit_state_at(o, o.snapshots[0].t + 300);
  CHECK(distance(mid.r, kepler_propagate(o.snapshots[0].s, 300, c::GM_EARTH).r) == 0.0);
  CHECK(std::fabs(norm(mid.r) - norm(o.snapshots[0].s.r)) < 30e3);
  // clamped to the run: before the first snapshot and after the end
  CHECK(distance(orbit_state_at(o, 0).r, o.snapshots.front().s.r) < 1e-6);
  CHECK(distance(orbit_state_at(o, o.end_time + 1e6).r, o.snapshots.back().s.r) < 1e-6);
  CHECK(orbit_state_at(OrbitResult{}, 1000).r.x == 0.0);
}

TEST_CASE("two-body propagation matches Kepler's equation") {
  const double mu = c::GM_EARTH;
  struct Case {
    Elements el;
    double dt;
  };
  const Case cases[] = {
      {{c::WGS84_A + 500e3, 0.001, 51.6 * c::DEG, 0.3, 0.2, 0.1}, 600},
      {{c::WGS84_A + 500e3, 0.001, 51.6 * c::DEG, 0.3, 0.2, 0.1}, -3000},
      {{c::WGS84_A + 500e3, 0.001, 51.6 * c::DEG, 0.3, 0.2, 0.1}, 30 * c::DAY},
      {{24'371e3, 0.7306, 28.5 * c::DEG, 1.0, 3.0, 0.2}, 5 * 3600.0},  // GTO near perigee
      {{24'371e3, 0.7306, 28.5 * c::DEG, 1.0, 3.0, 3.0}, 400.0},       // GTO near apogee
      {{0.6 * c::WGS84_A, 0.7, 40 * c::DEG, 2.0, 1.0, 2.5}, 300.0},   // suborbital ellipse
  };
  for (const Case& k : cases) {
    const State6 s0 = elements_to_rv(k.el, mu);
    const double n = std::sqrt(mu / (k.el.a * k.el.a * k.el.a));
    Elements el1 = k.el;
    el1.mean_anomaly = k.el.mean_anomaly + n * k.dt;
    const State6 want = elements_to_rv(el1, mu);
    const State6 got = kepler_propagate(s0, k.dt, mu);
    CHECK(distance(got.r, want.r) < 1e-3);
    CHECK(distance(got.v, want.v) < 1e-6);
  }
  // hyperbolic: energy conserved, back and forth returns the state
  const State6 h0{{7000e3, 0, 0}, {0, 12e3, 1e3}};
  const State6 h1 = kepler_propagate(h0, 2000, mu);
  const auto energy = [&](const State6& s) { return 0.5 * dot(s.v, s.v) - mu / norm(s.r); };
  CHECK(energy(h1) == doctest::Approx(energy(h0)).epsilon(1e-9));
  CHECK(distance(kepler_propagate(h1, -2000, mu).r, h0.r) < 1e-3);
  // zero step: the state itself
  CHECK(kepler_propagate(h0, 0, mu).r.x == h0.r.x);
}

TEST_CASE("playback with single orbit snapshot") {
  const MissionResult r = single_snapshot_result();
  const Timeline tl = make_timeline(r);
  CHECK(tl.t_launch == 0.0);
  CHECK(tl.t_sep == doctest::Approx(12.0));
  CHECK(tl.t_end == tl.t_sep);
  CHECK(phase_at(tl, tl.t_end) == Phase::Ascent);  // no orbit part to play

  const State6& snap = r.orbit.snapshots.front().s;
  for (double t : {tl.t_end, 0.0, 1e6}) {
    const State6 s = orbit_state_at(r.orbit, t);
    CHECK(s.r.x == snap.r.x);
    CHECK(s.r.y == snap.r.y);
    CHECK(s.v.y == snap.v.y);
  }

  PlaybackClock clock(tl);
  clock.paused = false;
  clock.set_speed_ascent(10);
  clock.tick(0.5);
  CHECK(clock.t() == doctest::Approx(5.0));
  CHECK_FALSE(clock.paused);
  clock.tick(1.0);
  CHECK(clock.t() == tl.t_end);
  CHECK(clock.paused);
  CHECK(clock.at_end());
  clock.paused = false;
  clock.tick(1.0);
  CHECK(clock.t() == tl.t_end);
  CHECK(clock.paused);

  CHECK(bar_fraction(tl, 6.0) == doctest::Approx(0.5));  // the ascent fills the bar
  const std::vector<TimeMark> marks = time_marks(r);
  REQUIRE(marks.size() == 2);
  CHECK(marks[0].kind == MarkKind::FlightEnd);
  CHECK(marks[1].kind == MarkKind::Reentry);
  CHECK(marks[1].label_ko == "재진입");
}

TEST_CASE("clock speeds") {
  const Timeline tl{0, 600, 600 + 30 * c::DAY};
  PlaybackClock clock(tl);
  CHECK(clock.paused);  // a new clock waits
  CHECK(clock.t() == 0.0);
  clock.tick(1);
  CHECK(clock.t() == 0.0);

  clock.paused = false;
  clock.set_speed_ascent(10);
  clock.tick(1);
  CHECK(clock.t() == 10.0);

  clock.seek(tl.t_sep);
  clock.set_speed_orbit_days_per_s(10);
  clock.tick(1);
  CHECK(clock.t() == 600.0 + 864000.0);

  // across the separation: 0.5 s at x10 to it, then 0.5 s at 1 day/s
  clock.seek(595);
  clock.set_speed_orbit_days_per_s(1);
  clock.tick(1);
  CHECK(clock.t() == doctest::Approx(600.0 + 43200.0));

  clock.set_speed_ascent(0);  // ignored
  clock.set_speed_orbit_days_per_s(-1);
  CHECK(clock.speed_ascent() == 10.0);
  CHECK(clock.speed_orbit_days_per_s() == 1.0);

  // stops at the end
  clock.set_speed_orbit_days_per_s(100);
  clock.tick(1);
  CHECK(clock.t() == tl.t_end);
  CHECK(clock.paused);

  clock.seek(-5);
  CHECK(clock.t() == 0.0);
  clock.seek(1e12);
  CHECK(clock.t() == tl.t_end);
  clock.seek(std::nan(""));
  CHECK(clock.t() == tl.t_end);
}

TEST_CASE("time bar gives the ascent a fifth") {
  const Timeline tl{0, 600, 600 + 7305 * c::DAY};  // 20 years
  CHECK(bar_fraction(tl, 0) == 0.0);
  CHECK(bar_fraction(tl, 300) == doctest::Approx(0.1));
  CHECK(bar_fraction(tl, 600) == doctest::Approx(kAscentBarShare));
  CHECK(bar_fraction(tl, tl.t_end) == 1.0);
  CHECK(bar_fraction(tl, -10) == 0.0);
  CHECK(bar_fraction(tl, 2 * tl.t_end) == 1.0);
  CHECK(bar_time(tl, 0.0) == 0.0);
  CHECK(bar_time(tl, kAscentBarShare) == doctest::Approx(600.0));
  CHECK(bar_time(tl, 0.6) == doctest::Approx(600 + 0.5 * (tl.t_end - 600)));
  CHECK(bar_time(tl, 1.5) == tl.t_end);
  CHECK(bar_time(tl, -1) == 0.0);

  std::mt19937_64 rng(7);
  std::uniform_real_distribution<double> pick(0, tl.t_end);
  double worst = 0;
  for (int k = 0; k < 10000; ++k) {
    const double t = pick(rng);
    worst = std::max(worst, std::fabs(bar_time(tl, bar_fraction(tl, t)) - t));
  }
  CHECK(worst < 1e-6);  // seconds, over 20 years

  // marks from the events
  MissionResult r;
  r.events = {{0, "이륙"},           {60, "최대 동압"},       {150, "1단 정지·분리"}, {170, "페어링 분리"},
              {152, "2단 점화"},     {400, "2단 정지·분리"}, {402, "3단 점화"},       {580, "엔진 정지"},
              {590, "위성 분리"},    {9e7, "재진입"}};
  std::stable_sort(r.events.begin(), r.events.end(),
                   [](const MissionEvent& a, const MissionEvent& b) { return a.t < b.t; });
  const std::vector<TimeMark> marks = time_marks(r);
  REQUIRE(marks.size() == 4);
  CHECK(marks[0].kind == MarkKind::StageSeparation);
  CHECK(marks[0].t == 150.0);
  CHECK(marks[1].kind == MarkKind::StageSeparation);
  CHECK(marks[1].label_ko == "2단 정지·분리");
  CHECK(marks[2].kind == MarkKind::PayloadSeparation);
  CHECK(marks[3].kind == MarkKind::Reentry);
  CHECK(marks[3].t == 9e7);
}

TEST_CASE("ascent pose interpolates between samples") {
  // uniformly accelerated motion: the cubic Hermite curve through r, v reproduces it
  const Vec3 r0{c::WGS84_A, 0, 0}, v0{100, 400, -50}, acc{12, -3, 5};
  std::vector<AscentSample> samples;
  for (int i = 0; i <= 10; ++i) {
    AscentSample a;
    a.t = 0.1 * i;
    a.r = r0 + v0 * a.t + 0.5 * a.t * a.t * acc;
    a.v = v0 + a.t * acc;
    a.stage = i < 6 ? 0 : 1;
    a.prop_kg = static_cast<float>(i < 6 ? 1000 - 100 * i : 2000 - 100 * i);
    samples.push_back(a);
  }
  samples[1].q = {1, 0, 0, 0};
  samples[2].q = {std::cos(c::PI / 4), 0, 0, std::sin(c::PI / 4)};  // 90 deg about z

  for (double t : {0.0, 0.05, 0.37, 0.6, 0.99}) {
    const AscentPose p = ascent_pose_at(samples, t);
    CHECK(distance(p.r, r0 + v0 * t + 0.5 * t * t * acc) < 1e-6);
    CHECK(distance(p.v, v0 + t * acc) < 1e-6);
  }
  CHECK(ascent_pose_at(samples, 0.55).stage == 0);
  CHECK(ascent_pose_at(samples, 0.65).stage == 1);
  CHECK(ascent_pose_at(samples, 0.25).prop_kg == doctest::Approx(750.0));  // linear within a stage
  CHECK(ascent_pose_at(samples, 0.55).prop_kg == doctest::Approx(500.0));  // the earlier sample's at a separation
  CHECK(distance(ascent_pose_at(samples, -1).r, samples.front().r) == 0.0);
  CHECK(distance(ascent_pose_at(samples, 5).r, samples.back().r) == 0.0);

  const d3::Quat q = ascent_pose_at(samples, 0.15).q;  // half way from 0 to 90 deg
  CHECK(d3::qnorm(q) == doctest::Approx(1.0));
  const Vec3 x = d3::rotate(q, {1, 0, 0});
  CHECK(std::atan2(x.y, x.x) == doctest::Approx(c::PI / 4));
  CHECK(ascent_pose_at({}, 1.0).r.x == 0.0);
}

TEST_CASE("sun direction and Earth angle follow the result") {
  MissionResult r;
  CHECK(sun_dir_at(r, 5).x == 1.0);  // none: +x
  r.sun_dir = {{0, {1, 0, 0}}, {10, {0, 1, 0}}, {3610, {0, 0, 1}}};
  const Vec3 mid = sun_dir_at(r, 5);
  CHECK(mid.x == doctest::Approx(std::sqrt(0.5)));
  CHECK(mid.y == doctest::Approx(std::sqrt(0.5)));
  CHECK(norm(mid) == doctest::Approx(1.0));
  CHECK(sun_dir_at(r, -1).x == 1.0);
  CHECK(sun_dir_at(r, 1e6).z == 1.0);
  CHECK(sun_dir_at(r, 10).y == 1.0);

  r.theta0 = 1.25;
  CHECK(earth_angle(r, 0) == 1.25);
  CHECK(earth_angle(r, 1000) == doctest::Approx(1.25 + c::OMEGA_EARTH * 1000));
}
