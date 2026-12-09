#pragma once
// Atmosphere for the simulation's "true environment": NRLMSISE-00 (C version, public domain)
// plus a synthetic 11-year solar cycle. See docs/decisions/0002-atmosphere-model.md.
//
// THREAD SAFETY: NRLMSISE-00 keeps static state internally. msis() and Atmosphere::at()
// must only be called from ONE thread (the physics thread).
#include "fts/ephemeris.hpp"
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

namespace fts {

struct SolarCycle {
  double f_min = 70, f_max = 180;
  double phase0 = 0;  // 0 = minimum, 4/11 = maximum
  double ap = 15;
  // F10.7 at simulation time t [s]: 11 x 365.25-day period, 4-year rise, 7-year decline.
  double f107(double t) const;
  // Cycle whose time 0 corresponds to time dt of this one; phase0 wrapped to [0,1).
  SolarCycle shifted(double dt) const;
};

struct AtmosphereState {
  double rho;          // kg/m^3 (total mass density incl. anomalous oxygen, d[5])
  double temperature;  // K
  double pressure;     // Pa
  double sound_speed;  // m/s, sqrt(1.4 p / rho)
};

// doy: continuous day of year; ut_seconds: Greenwich solar seconds; f107 = f107A.
AtmosphereState msis(const Geodetic& g, double doy, double ut_seconds, double f107, double ap);

struct MsisInputs {
  double doy, ut_seconds, lst_hours;
  Geodetic g;
};

class Atmosphere {
 public:
  // Ephemeris and SolarCycle are stored by value.
  Atmosphere(const Ephemeris& eph, const SolarCycle& solar) : eph_(eph), solar_(solar) {}
  MsisInputs inputs(double t, const Vec3& r_eci) const;
  AtmosphereState at(double t, const Vec3& r_eci) const;

 private:
  Ephemeris eph_;
  SolarCycle solar_;
};

}  // namespace fts
