#pragma once
// Values of the playback screen's information panel (plan Task 8), kept out of app/ so that
// they are tested without a window: the vehicle during the ascent and the satellite's orbit at
// a playback time. Pure functions of the result (two-body math only, no physics models): the
// screen thread may call them every frame.
//
// Times are world times [s] since lift-off, the time axis of MissionResult.
#include <limits>

#include "fts/sim/mission.hpp"

namespace fts::sim {

// The vehicle at world time t: the 10 Hz ascent samples linearly interpolated, the stage of
// the earlier sample and its propellant interpolated only within that stage (as
// ascent_pose_at). t is clamped to the first and the last sample (a non-finite t gives the
// first); all zero when there are no samples.
struct FlightReadout {
  double t_flight = 0;  // [s] since lift-off (the first sample)
  double alt_km = 0;    // geodetic altitude
  double speed = 0;     // inertial speed [m/s]
  double mach = 0;
  double q_kpa = 0;      // dynamic pressure
  double accel_g = 0;    // thrust acceleration [g0]; held at the earlier sample across a cutoff or ignition
  // total angle of attack; NaN where the flight computes no aerodynamic force (after the
  // fairing separation, AscentSample::alpha_deg); the earlier sample's value between the last
  // sample with a value and the first without
  double alpha_deg = 0;
  double gimbal_deg = 0;
  double prop_kg = 0;  // propellant left in the bottom stage
  int stage = 0;       // bottom stage, 0 = stage 1
};
FlightReadout ascent_readout(const MissionResult& r, double t);

// The satellite at world time t, t clamped to the orbit part [t_sep, t_end] of make_timeline
// (a non-finite t gives t_sep). Days are counted from the separation t_sep, the orbit run's
// start (OrbitScenario::t0).
struct OrbitReadout {
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

  double days = 0;  // (t - t_sep) / DAY
  // The daily mean (OrbitResult::daily) of the day that holds t, DailyMean::day =
  // floor(days) + 1, or the last one before it (the end of the run gives the last, possibly
  // partial, day). An orbit shorter than its first completed day (or a reentry on day 1) may
  // have none yet: has_daily false, day 0 and the values NaN.
  bool has_daily = false;
  int day = 0;
  double mean_alt_km = kNaN, f107 = kNaN;
  // Two-body elements (rv_to_elements, GM_EARTH) of the current state orbit_state_at(t),
  // altitudes from the equatorial radius 6,378,137 m, RAAN in [0, 360). An unbound state has
  // apogee +inf and its perigee from the conic. NaN when the result has no orbit snapshot.
  double perigee_km = kNaN, apogee_km = kNaN, incl_deg = kNaN, raan_deg = kNaN;
  // OrbitResult::reentered, and then reentry_day = (orbit.end_time - t_sep) / DAY, the days
  // from the separation to the reentry (0 when not reentered). Facts of the result, the same
  // at every t.
  bool reentered = false;
  double reentry_day = 0;
};
OrbitReadout orbit_readout(const MissionResult& r, double t);

// The graph position [days since the orbit's start] of the daily mean of `day` (DailyMean::day,
// from 1): the middle of the part of that day the run computed, `days` being the computed
// period (a last day the run ended inside is shorter than a day).
double daily_mean_x(int day, double days);

// The event list's highlighted row at world time t: the latest event at or before t; when
// several share that time and the user clicked one of them (`clicked`, an index or -1), that
// one. -1 before the first event.
int highlighted_event(const std::vector<MissionEvent>& events, double t, int clicked);

}  // namespace fts::sim
