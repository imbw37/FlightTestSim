#include <doctest/doctest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/orbit_mission.hpp"
#include "fts/sim/playback.hpp"
#include "fts/sim/readouts.hpp"

using namespace fts;
using namespace fts::sim;

namespace {

constexpr double kTSep = 500.0;

// 500 km circular-ish LEO at 51.6 deg, RAAN 0.3 rad.
State6 leo_state() {
  return elements_to_rv({c::WGS84_A + 500e3, 0.001, 51.6 * c::DEG, 0.3, 0.2, 0.1}, c::GM_EARTH);
}

// Four 10 Hz samples; stage 1 burns out between the third and the fourth.
std::vector<AscentSample> four_samples() {
  std::vector<AscentSample> s;
  for (int i = 0; i < 4; ++i) {
    AscentSample a;
    a.t = 0.1 * i;
    a.alt_km = 10.0f * i;
    a.speed = 100.0f * i;
    a.mach = 1.0f * i;
    a.q_kpa = 2.0f * i;
    a.accel_g = 1.0f + i;
    a.alpha_deg = 0.5f * i;
    a.gimbal_deg = 0.25f * i;
    a.prop_kg = 1000.0f - 100.0f * i;
    a.stage = 0;
    s.push_back(a);
  }
  s[3].stage = 1;
  s[3].prop_kg = 5000;
  return s;
}

// An ascent to kTSep, then `days` of orbit: snapshots every 600 s (two-body), one daily mean
// per started day (mean altitude 498 - day km, F10.7 69.5 + day), end_time kTSep + days DAY.
MissionResult orbit_result(double days) {
  MissionResult r;
  AscentSample a0, a1;
  a1.t = kTSep;
  a1.r = leo_state().r;
  a1.v = leo_state().v;
  r.ascent = {a0, a1};
  r.insertion.sep_time = kTSep;
  const double t_end = kTSep + days * c::DAY;
  for (double t = kTSep;; t = std::min(t + 600.0, t_end)) {
    r.orbit.snapshots.push_back({t, kepler_propagate(leo_state(), t - kTSep, c::GM_EARTH)});
    if (t >= t_end) break;
  }
  r.orbit.end_time = t_end;
  for (int d = 1; d < days + 1; ++d)
    r.orbit.daily.push_back({d, 498.0 - d, 0, 0, 0, 0, 0, 0, 69.5 + d});
  return r;
}

double perigee_km_of(const State6& s) {
  const Elements el = rv_to_elements(s, c::GM_EARTH);
  return (el.a * (1 - el.e) - c::WGS84_A) / 1e3;
}

double apogee_km_of(const State6& s) {
  const Elements el = rv_to_elements(s, c::GM_EARTH);
  return (el.a * (1 + el.e) - c::WGS84_A) / 1e3;
}

}  // namespace

TEST_CASE("ascent_readout interpolates") {
  MissionResult r;
  r.ascent = four_samples();

  const FlightReadout mid = ascent_readout(r, 0.05);  // halfway between samples 0 and 1
  CHECK(mid.t_flight == doctest::Approx(0.05));
  CHECK(mid.alt_km == doctest::Approx(5.0));
  CHECK(mid.speed == doctest::Approx(50.0));
  CHECK(mid.mach == doctest::Approx(0.5));
  CHECK(mid.q_kpa == doctest::Approx(1.0));
  CHECK(mid.accel_g == doctest::Approx(1.5));
  CHECK(mid.alpha_deg == doctest::Approx(0.25));
  CHECK(mid.gimbal_deg == doctest::Approx(0.125));
  CHECK(mid.prop_kg == doctest::Approx(950.0));
  CHECK(mid.stage == 0);

  // Across the stage change: the earlier sample's stage and propellant, the rest linear.
  const FlightReadout change = ascent_readout(r, 0.275);
  CHECK(change.stage == 0);
  CHECK(change.prop_kg == doctest::Approx(800.0));
  CHECK(change.alt_km == doctest::Approx(27.5));
  CHECK(change.accel_g == doctest::Approx(3.75));

  // At a sample's own time: that sample.
  const FlightReadout at = ascent_readout(r, 0.2);
  CHECK(at.alt_km == doctest::Approx(20.0));
  CHECK(at.prop_kg == doctest::Approx(800.0));

  // Clamped to the first and the last sample.
  const FlightReadout before = ascent_readout(r, -3.0);
  CHECK(before.t_flight == 0.0);
  CHECK(before.alt_km == 0.0);
  CHECK(before.prop_kg == doctest::Approx(1000.0));
  const FlightReadout after = ascent_readout(r, 1e9);
  CHECK(after.t_flight == doctest::Approx(0.3));
  CHECK(after.alt_km == doctest::Approx(30.0));
  CHECK(after.stage == 1);
  CHECK(after.prop_kg == doctest::Approx(5000.0));

  // One sample, no samples, a non-finite time: no interpolation, no crash.
  r.ascent.resize(1);
  CHECK(ascent_readout(r, 7.0).alt_km == 0.0);
  CHECK(ascent_readout(r, std::numeric_limits<double>::quiet_NaN()).t_flight == 0.0);
  r.ascent.clear();
  const FlightReadout none = ascent_readout(r, 1.0);
  CHECK(none.t_flight == 0.0);
  CHECK(none.alt_km == 0.0);
  CHECK(none.stage == 0);
}

TEST_CASE("ascent_readout: no angle of attack where the flight computes no aerodynamic force") {
  // AscentSample::alpha_deg is NaN from the fairing separation on (ascent.hpp)
  MissionResult r;
  r.ascent = four_samples();
  r.ascent[2].alpha_deg = std::numeric_limits<float>::quiet_NaN();
  r.ascent[3].alpha_deg = std::numeric_limits<float>::quiet_NaN();

  // at a sample without a value, between two of them and at the end: no value
  CHECK(std::isnan(ascent_readout(r, 0.2).alpha_deg));
  CHECK(std::isnan(ascent_readout(r, 0.25).alpha_deg));
  CHECK(std::isnan(ascent_readout(r, 1e9).alpha_deg));
  // between the last sample with a value and the first without: the earlier sample's value
  CHECK(ascent_readout(r, 0.15).alpha_deg == doctest::Approx(0.5));
  CHECK(ascent_readout(r, 0.1).alpha_deg == doctest::Approx(0.5));
  // before that: interpolated as ever
  CHECK(ascent_readout(r, 0.05).alpha_deg == doctest::Approx(0.25));
  // the other values are not touched
  const FlightReadout f = ascent_readout(r, 0.25);
  CHECK(f.alt_km == doctest::Approx(25.0));
  CHECK(f.q_kpa == doctest::Approx(5.0));
  CHECK(f.accel_g == doctest::Approx(3.5));
  CHECK(f.gimbal_deg == doctest::Approx(0.625));
  CHECK(f.speed == doctest::Approx(250.0));
  CHECK(f.mach == doctest::Approx(2.5));
  CHECK(f.prop_kg == doctest::Approx(800.0));  // across the stage change: the earlier sample's
  CHECK(f.stage == 0);
  CHECK(f.t_flight == doctest::Approx(0.25));
}

TEST_CASE("find_index over daily means") {
  std::vector<DailyMean> daily;
  for (int d = 1; d <= 5; ++d) daily.push_back({d, 0, 0, 0, 0, 0, 0, 0, 0});
  CHECK(find_index(daily, 1) == 0);
  CHECK(find_index(daily, 3) == 2);
  CHECK(find_index(daily, 9) == 4);
  CHECK(find_index(daily, 0) == 0);
  CHECK(find_index(std::vector<DailyMean>{}, 2) == 0);
}

TEST_CASE("orbit_readout picks the day") {
  const MissionResult r = orbit_result(3.0);

  const double t = kTSep + 1.5 * c::DAY;  // within day 2
  const OrbitReadout o = orbit_readout(r, t);
  CHECK(o.days == doctest::Approx(1.5));
  REQUIRE(o.has_daily);
  CHECK(o.day == 2);
  CHECK(o.mean_alt_km == doctest::Approx(496.0));
  CHECK(o.f107 == doctest::Approx(71.5));
  // Elements of the current two-body state, not of a snapshot or a daily mean.
  const State6 s = orbit_state_at(r.orbit, t);
  CHECK(o.perigee_km == doctest::Approx(perigee_km_of(s)).epsilon(1e-12));
  CHECK(o.apogee_km == doctest::Approx(apogee_km_of(s)).epsilon(1e-12));
  CHECK(o.perigee_km < o.apogee_km);
  CHECK(o.incl_deg == doctest::Approx(51.6));
  CHECK(o.raan_deg == doctest::Approx(0.3 / c::DEG));
  CHECK_FALSE(o.reentered);
  CHECK(o.reentry_day == 0.0);

  CHECK(orbit_readout(r, kTSep + 0.25 * c::DAY).day == 1);
  CHECK(orbit_readout(r, kTSep + 2.0 * c::DAY).day == 3);  // day 3 starts at 2 days
  // Clamped to the orbit part: before the separation day 1, after the end the last day.
  const OrbitReadout early = orbit_readout(r, 10.0);
  CHECK(early.days == 0.0);
  CHECK(early.day == 1);
  const OrbitReadout late = orbit_readout(r, kTSep + 40.0 * c::DAY);
  CHECK(late.days == doctest::Approx(3.0));
  CHECK(late.day == 3);
  CHECK(late.mean_alt_km == doctest::Approx(495.0));

  // An orbit shorter than its first daily mean: the elements, but no daily values yet.
  MissionResult no_daily = r;
  no_daily.orbit.daily.clear();
  const OrbitReadout n = orbit_readout(no_daily, t);
  CHECK_FALSE(n.has_daily);
  CHECK(n.day == 0);
  CHECK(std::isnan(n.mean_alt_km));
  CHECK(std::isnan(n.f107));
  CHECK(n.perigee_km == doctest::Approx(o.perigee_km));
  CHECK(n.incl_deg == doctest::Approx(51.6));

  // Without snapshots (a result that never reaches playback): no elements, no crash.
  MissionResult empty;
  const OrbitReadout e = orbit_readout(empty, 100.0);
  CHECK_FALSE(e.has_daily);
  CHECK(std::isnan(e.perigee_km));
  CHECK(std::isnan(e.incl_deg));
}

TEST_CASE("orbit_readout of an unbound state") {
  MissionResult r;
  const State6 s0 = leo_state();
  const State6 escape{s0.r, 1.5 * s0.v};  // well above the escape speed
  r.orbit.snapshots = {{kTSep, escape}};
  r.orbit.end_time = kTSep;
  const OrbitReadout o = orbit_readout(r, kTSep);
  CHECK(std::isinf(o.apogee_km));
  CHECK(o.apogee_km > 0);
  CHECK(std::isfinite(o.perigee_km));
  CHECK(o.perigee_km == doctest::Approx(perigee_km_of(s0)).epsilon(0.02));  // near the LEO perigee
  CHECK(o.incl_deg == doctest::Approx(51.6));
  CHECK(o.raan_deg == doctest::Approx(0.3 / c::DEG));
}

TEST_CASE("reentry reported") {
  MissionResult r = orbit_result(2.25);
  r.orbit.reentered = true;
  const OrbitReadout o = orbit_readout(r, kTSep + 2.1 * c::DAY);
  CHECK(o.reentered);
  CHECK(o.reentry_day == doctest::Approx(2.25));
  CHECK(o.day == 3);  // the partial last day
  CHECK(orbit_readout(r, kTSep).reentry_day == doctest::Approx(2.25));  // a fact of the result
  CHECK(orbit_readout(r, kTSep + 9 * c::DAY).days == doctest::Approx(2.25));

  // A flight that fell back at once (Review Focus 2): one snapshot, end_time = separation.
  MissionResult failed;
  AscentSample a0, a1;
  a1.t = 12.0;
  a1.r = {c::WGS84_A + 3e3, 0, 0};
  a1.v = {50, 465, 0};
  failed.ascent = {a0, a1};
  failed.insertion.sep_time = 12.0;
  failed.orbit.snapshots = {{12.0, {a1.r, a1.v}}};
  failed.orbit.reentered = true;
  failed.orbit.end_time = 12.0;
  for (double t : {0.0, 12.0, 1e6}) {
    const OrbitReadout f = orbit_readout(failed, t);
    CHECK(f.reentered);
    CHECK(f.reentry_day == 0.0);
    CHECK(f.days == 0.0);
    CHECK_FALSE(f.has_daily);
    CHECK(f.perigee_km < 0);  // the conic dips into the Earth
    CHECK(std::isfinite(f.apogee_km));
  }
}

TEST_CASE("daily mean at the middle of the part of its day that was computed") {
  CHECK(daily_mean_x(1, 3.0) == 0.5);
  CHECK(daily_mean_x(3, 3.0) == 2.5);
  CHECK(daily_mean_x(3, 2.25) == 2.125);  // the last day holds a quarter of a day
  CHECK(daily_mean_x(1, 0.1) == doctest::Approx(0.05));
  CHECK(daily_mean_x(2, 7305.0) == 1.5);
}

TEST_CASE("event list: the clicked one of events at the same time stays highlighted") {
  const std::vector<MissionEvent> ev = {{0.0, "이륙"}, {409.8, "엔진 정지"}, {409.8, "관성 비행"}, {3134.3, "재점화"}};
  CHECK(highlighted_event(ev, -1.0, -1) == -1);  // none passed yet
  CHECK(highlighted_event(ev, 100.0, -1) == 0);
  CHECK(highlighted_event(ev, 409.8, -1) == 2);   // the latest passed
  CHECK(highlighted_event(ev, 409.8, 1) == 1);    // clicked: that one, at its time
  CHECK(highlighted_event(ev, 409.9, 1) == 2);    // the time moved on: the latest again
  CHECK(highlighted_event(ev, 5000.0, 7) == 3);   // an index out of range is ignored
}
