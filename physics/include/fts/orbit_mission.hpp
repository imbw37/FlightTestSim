#pragma once
// Orbit mission runner: propagates a satellite with the full force model until
// the maximum duration or reentry, recording snapshots and daily mean elements.
// Thread safety: run_orbit calls NRLMSISE-00, which keeps static state and is
// not thread-safe. Call it from one thread at a time.
#include <atomic>
#include <functional>
#include <vector>

#include "fts/atmosphere.hpp"
#include "fts/dop853.hpp"
#include "fts/forces.hpp"
#include "fts/gravity.hpp"
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

namespace fts {

struct OrbitScenario {
  State6 initial;  // ECI at t = t0
  double t0 = 0;   // world time [s] at which `initial` holds
  WorldEpoch epoch;
  SatelliteParams sat;
  SolarCycle solar;
  int gravity_degree = 36;
  double rtol = 1e-13;
  double max_days = 7305;
  double snapshot_interval = 600;
  double reentry_altitude = 120e3;  // geodetic [m]
  // Force terms (validation sensitivity runs). Both on reproduce the product's orbit.
  bool third_body = true;  // Sun and Moon
  bool srp = true;         // solar radiation pressure
};

struct Snapshot {
  double t;
  State6 s;
};

// Time-weighted (by integration step) mean of osculating quantities over one day.
// raan_deg is unwrapped (continuous across 0/360).
struct DailyMean {
  int day;  // starts at 1; floor((t - t0)/DAY) + 1
  double mean_alt_km, perigee_alt_km, apogee_alt_km, a_km, e, i_deg, raan_deg, f107;
};

struct OrbitResult {
  std::vector<Snapshot> snapshots;
  std::vector<DailyMean> daily;
  bool reentered = false;
  bool cancelled = false;  // stopped by the cancel flag
  // World time of the last propagated state: the reentry time if reentered,
  // t0 + max_days * 86400 if the satellite survives, t0 if it starts below the reentry altitude.
  double end_time = 0;
  Dop853Stats stats;
};

using Progress = std::function<void(double fraction, double t)>;

// Throws std::invalid_argument if the scenario is out of range.
// on_day (optional) is called with each daily mean as it is completed, the partial last day
// included, in the order of OrbitResult::daily and with the same values (live progress).
OrbitResult run_orbit(const OrbitScenario&, const GravityField&, const Progress& progress = {},
                   const std::atomic<bool>* cancel = nullptr,
                   const std::function<void(const DailyMean&)>& on_day = {});

}  // namespace fts
