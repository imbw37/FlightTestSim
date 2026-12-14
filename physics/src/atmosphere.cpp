#include "fts/atmosphere.hpp"

#include <cmath>

#include "fts/constants.hpp"

extern "C" {
#include "nrlmsise-00.h"
}

namespace fts {

namespace {
constexpr double kBoltzmann = 1.380649e-23;

double wrap_hours(double h) {
  double r = std::fmod(h, 24.0);
  if (r < 0) r += 24.0;
  return r;
}
}  // namespace

double SolarCycle::f107(double t) const {
  const double period = 11.0 * 365.25 * c::DAY;
  const double r = 4.0 / 11.0;
  double phase = std::fmod(phase0 + t / period, 1.0);
  if (phase < 0) phase += 1.0;
  double g;
  if (phase < r) {
    double s = std::sin(0.5 * c::PI * phase / r);
    g = s * s;
  } else {
    double s = std::cos(0.5 * c::PI * (phase - r) / (1.0 - r));
    g = s * s;
  }
  return f_min + (f_max - f_min) * g;
}

SolarCycle SolarCycle::shifted(double dt) const {
  SolarCycle s = *this;
  s.phase0 = std::fmod(phase0 + dt / (11.0 * 365.25 * c::DAY), 1.0);
  if (s.phase0 < 0) s.phase0 += 1.0;
  return s;
}

AtmosphereState msis(const Geodetic& g, double doy, double ut_seconds, double f107, double ap) {
  nrlmsise_flags flags;
  flags.switches[0] = 1;  // SI units
  for (int i = 1; i < 24; i++) flags.switches[i] = 1;

  double lon_deg = g.lon / c::DEG;
  double lon360 = std::fmod(lon_deg, 360.0);
  if (lon360 < 0) lon360 += 360.0;

  nrlmsise_input in;
  in.year = 0;
  in.doy = doy;
  in.sec = ut_seconds;
  in.alt = g.h / 1000.0;
  in.g_lat = g.lat / c::DEG;
  in.g_long = lon360;
  in.lst = wrap_hours(ut_seconds / 3600.0 + lon360 / 15.0);
  in.f107A = f107;
  in.f107 = f107;
  in.ap = ap;
  in.ap_a = nullptr;

  nrlmsise_output out;
  gtd7d(&in, &flags, &out);

  AtmosphereState s;
  s.rho = out.d[5];
  s.temperature = out.t[1];
  double n = out.d[0] + out.d[1] + out.d[2] + out.d[3] + out.d[4] + out.d[6] + out.d[7];
  s.pressure = n * kBoltzmann * out.t[1];
  s.sound_speed = std::sqrt(1.4 * s.pressure / s.rho);
  return s;
}

MsisInputs Atmosphere::inputs(double t, const Vec3& r_eci) const {
  double theta = eph_.earth_rotation_angle(t);
  MsisInputs m;
  m.g = ecef_to_geodetic(eci_to_ecef(r_eci, theta));
  m.doy = eph_.day_of_year(t);
  m.ut_seconds = eph_.greenwich_solar_seconds(t);
  m.lst_hours = wrap_hours(m.ut_seconds / 3600.0 + m.g.lon / c::DEG / 15.0);
  return m;
}

AtmosphereState Atmosphere::at(double t, const Vec3& r_eci) const {
  MsisInputs m = inputs(t, r_eci);
  return msis(m.g, m.doy, m.ut_seconds, solar_.f107(t), solar_.ap);
}

}  // namespace fts
