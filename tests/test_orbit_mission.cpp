#include <doctest/doctest.h>

#include <limits>

#include <chrono>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/ephemeris.hpp"
#include "fts/gravity.hpp"
#include "fts/orbit_mission.hpp"
#include "fts/time_frames.hpp"

using namespace fts;

namespace {

const GravityField& egm() {
  static const GravityField g =
      GravityField::load_gfc(std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc", 36);
  return g;
}

OrbitScenario leo(double alt, double inc_deg, double days) {
  OrbitScenario sc;
  Elements el{c::WGS84_A + alt, 0.0005, inc_deg * c::DEG, 0.3, 0.2, 0.0};
  sc.initial = elements_to_rv(el, c::GM_EARTH);
  sc.epoch = WorldEpoch{2.5, 0, 445.0};
  sc.sat = {0.022, 0.013};
  sc.max_days = days;
  return sc;
}

OrbitScenario geo(double days) {
  OrbitScenario sc;
  Elements el{42164170.0, 0.0002, 0.05 * c::DEG, 0.3, 0.2, 0.0};
  sc.initial = elements_to_rv(el, c::GM_EARTH);
  sc.epoch = make_world_epoch({3, 21, 12.0, 0});
  sc.sat = {0.022, 0.013};
  sc.max_days = days;
  return sc;
}

double now_s() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

TEST_CASE("snapshot and daily counts") {
  const auto r = run_orbit(leo(700e3, 51.6, 1), egm());
  CHECK(r.snapshots.size() == 145);
  CHECK(r.daily.size() == 1);
  CHECK(r.end_time == 86400.0);
  CHECK(r.daily[0].day == 1);
  CHECK_FALSE(r.reentered);
  CHECK(r.daily[0].mean_alt_km > 600);
  CHECK(r.daily[0].mean_alt_km < 800);
}

TEST_CASE("deterministic") {
  const auto a = run_orbit(leo(700e3, 51.6, 1), egm());
  const auto b = run_orbit(leo(700e3, 51.6, 1), egm());
  REQUIRE(a.snapshots.size() == b.snapshots.size());
  CHECK(std::memcmp(a.snapshots.data(), b.snapshots.data(),
                    a.snapshots.size() * sizeof(Snapshot)) == 0);
}

TEST_CASE("400 km at solar maximum reenters") {
  OrbitScenario sc = leo(400e3, 51.6, 400);
  sc.solar.phase0 = 4.0 / 11.0;
  const double t0 = now_s();
  const auto r = run_orbit(sc, egm());
  const double days = r.end_time / 86400.0;
  std::printf("400 km solar max: reentry %.2f days, accepted %ld rejected %ld, %.1f s\n", days,
              r.stats.accepted, r.stats.rejected, now_s() - t0);
  CHECK(r.reentered);
  CHECK(days >= 88.0);
  CHECK(days <= 97.5);
}

TEST_SUITE("slow") {
  TEST_CASE("600 km lifetime from solar minimum") {
    OrbitScenario sc = leo(600e3, 51.6, 7305);
    sc.solar.phase0 = 0;
    const double t0 = now_s();
    const auto r = run_orbit(sc, egm());
    const double days = r.end_time / 86400.0;
    std::printf("600 km solar min: reentry %.2f days, accepted %ld rejected %ld, %.1f s\n", days,
                r.stats.accepted, r.stats.rejected, now_s() - t0);
    CHECK(r.reentered);
    CHECK(days >= 4839);
    CHECK(days <= 5138);
  }

  TEST_CASE("GEO longitude librates") {
    OrbitScenario sc = geo(3 * 365);
    const double a = 42164170.0;
    const double th0 = Ephemeris(sc.epoch).earth_rotation_angle(0);
    const Vec3 r = ecef_to_eci({a, 0, 0}, th0);
    const Vec3 zhat{0, 0, 1};
    sc.initial = {r, cross(zhat, normalized(r)) * std::sqrt(c::GM_EARTH / a)};
    const Ephemeris eph(sc.epoch);
    const double t0 = now_s();
    const auto res = run_orbit(sc, egm());
    double lon_prev = 0, lon_unw = 0, lmax = -1e9, lmin_after = 1e9;
    bool first = true, passed100 = false;
    for (const auto& s : res.snapshots) {
      const Vec3 e = eci_to_ecef(s.s.r, eph.earth_rotation_angle(s.t));
      const double lon = std::atan2(e.y, e.x);
      if (first) {
        lon_unw = lon;
        first = false;
      } else {
        lon_unw += std::remainder(lon - lon_prev, 2 * c::PI);
      }
      lon_prev = lon;
      const double deg = lon_unw / c::DEG;
      lmax = std::max(lmax, deg);
      if (deg > 100) passed100 = true;
      if (passed100) lmin_after = std::min(lmin_after, deg);
    }
    std::printf("GEO libration: max %.2f deg, min after 100 deg %.2f deg, %.1f s\n", lmax,
                lmin_after, now_s() - t0);
    CHECK(lmax > 100);
    CHECK(lmin_after < 40);
  }
}

TEST_CASE("polar orbit stays finite") {
  const auto r = run_orbit(leo(700e3, 90, 1), egm());
  for (const auto& s : r.snapshots) {
    CHECK(std::isfinite(s.t));
    CHECK(std::isfinite(s.s.r.x + s.s.r.y + s.s.r.z + s.s.v.x + s.s.v.y + s.s.v.z));
  }
  for (const auto& d : r.daily) CHECK(std::isfinite(d.a_km + d.e + d.i_deg + d.raan_deg));
}

TEST_CASE("start below reentry altitude ends immediately") {
  OrbitScenario sc;
  sc.initial = elements_to_rv({c::WGS84_A + 100e3, 0.0, 0.5, 0, 0, 0}, c::GM_EARTH);
  sc.epoch = WorldEpoch{2.5, 0, 445.0};
  sc.sat = {0.022, 0.013};
  const auto r = run_orbit(sc, egm());
  CHECK(r.reentered);
  CHECK(r.end_time == 0);
  CHECK(r.snapshots.size() == 1);
}

TEST_CASE("GEO one year inclination grows") {
  const auto r = run_orbit(geo(365), egm());
  REQUIRE(r.daily.size() == 365);
  const auto& d = r.daily.back();
  std::printf("GEO 1 yr: i = %.4f deg, accepted %ld rejected %ld\n", d.i_deg, r.stats.accepted,
              r.stats.rejected);
  CHECK(std::isfinite(d.i_deg));
  CHECK(std::isfinite(d.a_km));
  CHECK(d.i_deg >= 0.6);
  CHECK(d.i_deg <= 1.1);
}

TEST_CASE("eclipse season does not stall integrator") {
  const OrbitScenario with_srp = geo(3);
  OrbitScenario no_srp = with_srp;
  no_srp.sat.srp_bc = 0;
  const auto r1 = run_orbit(with_srp, egm());
  const auto r0 = run_orbit(no_srp, egm());
  CHECK_FALSE(r1.reentered);
  CHECK_FALSE(r0.reentered);
  CHECK(r1.end_time == 3 * 86400.0);
  CHECK(r0.end_time == 3 * 86400.0);
  CHECK(r1.stats.evaluations < 1.5 * r0.stats.evaluations);
}

TEST_CASE("invalid scenario throws") {
  OrbitScenario ok = leo(700e3, 51.6, 1);
  { auto s = ok; s.gravity_degree = 1; CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.rtol = 1e-3; CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.max_days = 0; CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.sat.drag_bc = -1; CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.sat.srp_bc = -1; CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.snapshot_interval = 0; CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  // the start time and the initial state must be finite (the screen's mission always passes finite ones)
  { auto s = ok; s.t0 = std::numeric_limits<double>::quiet_NaN(); CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.t0 = std::numeric_limits<double>::infinity(); CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.initial.r.x = std::numeric_limits<double>::quiet_NaN(); CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
  { auto s = ok; s.initial.v.z = std::numeric_limits<double>::infinity(); CHECK_THROWS_AS(run_orbit(s, egm()), std::invalid_argument); }
}

TEST_CASE("t0 equals shifted epoch") {
  const double T = 5000;
  OrbitScenario a = leo(400e3, 51.6, 1);
  a.initial = elements_to_rv(Elements{c::WGS84_A + 400e3, 0.0, 51.6 * c::DEG, 0.3, 0.2, 0.0},
                             c::GM_EARTH);
  a.solar.phase0 = 0.2;
  a.t0 = T;
  OrbitScenario b = a;
  b.t0 = 0;
  b.epoch = shift_epoch(a.epoch, T);
  b.solar = a.solar.shifted(T);
  const OrbitResult ra = run_orbit(a, egm());
  const OrbitResult rb = run_orbit(b, egm());
  REQUIRE(!ra.snapshots.empty());
  CHECK(ra.snapshots.front().t == T);
  CHECK(ra.daily.size() == rb.daily.size());
  const Vec3 pa = ra.snapshots.back().s.r, pb = rb.snapshots.back().s.r;
  CHECK(norm(Vec3{pa.x - pb.x, pa.y - pb.y, pa.z - pb.z}) < 1.0);
  CHECK(ra.end_time == doctest::Approx(T + 86400).epsilon(1e-12));
}

TEST_CASE("cancel stops run_orbit") {
  OrbitScenario sc = leo(400e3, 51.6, 365);
  sc.t0 = 1000;
  std::atomic<bool> flag{false};
  double t_cancel = -1;  // the program time of the progress report that asked to stop
  const OrbitResult r = run_orbit(sc, egm(), [&](double, double t) {
    if (t > sc.t0 + 0.5 * c::DAY && t_cancel < 0) t_cancel = t, flag = true;
  }, &flag);
  REQUIRE(t_cancel > 0);
  CHECK(r.cancelled);
  CHECK_FALSE(r.reentered);
  // stops at the next check after the request, long before the year ends
  CHECK(r.end_time >= t_cancel);
  CHECK(r.end_time < t_cancel + 0.5 * c::DAY);
  REQUIRE(r.snapshots.size() > 2);
  CHECK(r.snapshots.back().t == r.end_time);  // the state where it stopped (off the 600 s grid)

  // what was computed before the stop is what an uncancelled run computes
  OrbitScenario two_days = sc;
  two_days.max_days = 2;
  const OrbitResult full = run_orbit(two_days, egm());
  REQUIRE(full.snapshots.size() >= r.snapshots.size());
  for (size_t k = 0; k + 1 < r.snapshots.size(); ++k) {
    CAPTURE(k);
    CHECK(r.snapshots[k].t == full.snapshots[k].t);
    CHECK(r.snapshots[k].s.r.x == full.snapshots[k].s.r.x);
    CHECK(r.snapshots[k].s.v.z == full.snapshots[k].s.v.z);
  }
}

TEST_CASE("daily-mean callback reports every daily mean") {
  for (double days : {3.0, 2.5}) {  // 2.5: the partial last day is reported too
    CAPTURE(days);
    OrbitScenario sc = leo(400e3, 51.6, days);
    sc.t0 = 1000;
    std::vector<DailyMean> seen;
    const OrbitResult r = run_orbit(sc, egm(), {}, nullptr, [&](const DailyMean& d) { seen.push_back(d); });
    CHECK(r.daily.size() == 3);
    REQUIRE(seen.size() == r.daily.size());
    for (size_t i = 0; i < seen.size(); ++i) {
      CAPTURE(i);
      CHECK(seen[i].day == r.daily[i].day);
      CHECK(seen[i].mean_alt_km == r.daily[i].mean_alt_km);
      CHECK(seen[i].perigee_alt_km == r.daily[i].perigee_alt_km);
      CHECK(seen[i].apogee_alt_km == r.daily[i].apogee_alt_km);
      CHECK(seen[i].a_km == r.daily[i].a_km);
      CHECK(seen[i].e == r.daily[i].e);
      CHECK(seen[i].i_deg == r.daily[i].i_deg);
      CHECK(seen[i].raan_deg == r.daily[i].raan_deg);
      CHECK(seen[i].f107 == r.daily[i].f107);
    }
  }
}

TEST_CASE("force switches default on and change the orbit when off") {
  const OrbitScenario base = geo(3);
  CHECK(base.third_body);
  CHECK(base.srp);
  const auto a = run_orbit(base, egm());
  const auto b = run_orbit(base, egm());
  REQUIRE(a.snapshots.size() == b.snapshots.size());
  CHECK(std::memcmp(&a.snapshots.back().s, &b.snapshots.back().s, sizeof(State6)) == 0);
  OrbitScenario no3 = base;
  no3.third_body = false;
  OrbitScenario nosrp = base;
  nosrp.srp = false;
  const auto c3 = run_orbit(no3, egm());
  const auto cs = run_orbit(nosrp, egm());
  CHECK(norm(c3.snapshots.back().s.r - a.snapshots.back().s.r) > 1e3);
  CHECK(norm(cs.snapshots.back().s.r - a.snapshots.back().s.r) > 1.0);
}
