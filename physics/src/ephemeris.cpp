#include "fts/ephemeris.hpp"

#include <cmath>

#include "fts/constants.hpp"

namespace fts {

namespace {
constexpr double TWO_PI = 2.0 * c::PI;

// Ecliptic -> equatorial: rotation about x by +epsilon.
Vec3 ecliptic_to_equatorial(double x, double y, double z) {
  double ce = std::cos(c::OBLIQUITY_RAD), se = std::sin(c::OBLIQUITY_RAD);
  return {x, y * ce - z * se, y * se + z * ce};
}

double frac(double x) { return x - std::floor(x); }
}  // namespace

Ephemeris::Ephemeris(const WorldEpoch& epoch) : epoch_(epoch) {}

double Ephemeris::sun_ecliptic_lon(double t) const {
  return epoch_.sun_lon0 + TWO_PI * t / (c::SIDEREAL_YEAR_DAYS * c::DAY);
}

Vec3 Ephemeris::sun_position(double t) const {
  double lam = sun_ecliptic_lon(t);
  return ecliptic_to_equatorial(c::AU * std::cos(lam), c::AU * std::sin(lam), 0.0);
}

Vec3 Ephemeris::moon_position(double t) const {
  const double d = epoch_.moon_days0 + t / c::DAY;
  const double L = (218.3165 + 13.17639648 * d) * c::DEG;
  const double node = (125.0446 - 0.05295376 * d) * c::DEG;
  const double varpi = (83.3532 + 0.11140353 * d) * c::DEG;
  const double a = 384748e3, e = 0.0549, inc = 5.145 * c::DEG;

  const double M = std::remainder(L - varpi, TWO_PI);
  const double omega = varpi - node;

  double E = M + e * std::sin(M);
  for (int i = 0; i < 50; ++i) {
    double dE = (E - e * std::sin(E) - M) / (1.0 - e * std::cos(E));
    E -= dE;
    if (std::abs(dE) < 1e-15) break;
  }
  const double nu = 2.0 * std::atan2(std::sqrt(1.0 + e) * std::sin(E / 2.0),
                                     std::sqrt(1.0 - e) * std::cos(E / 2.0));
  const double r = a * (1.0 - e * std::cos(E));
  const double u = omega + nu;
  const double cu = std::cos(u), su = std::sin(u);
  const double cO = std::cos(node), sO = std::sin(node);
  const double ci = std::cos(inc), si = std::sin(inc);
  return ecliptic_to_equatorial(r * (cO * cu - sO * su * ci), r * (sO * cu + cO * su * ci),
                                r * su * si);
}

double Ephemeris::earth_rotation_angle(double t) const {
  return epoch_.theta0 + c::OMEGA_EARTH * t;
}

double Ephemeris::day_of_year(double t) const {
  double d = 79.0 + sun_ecliptic_lon(t) / TWO_PI * 365.25;
  return d - std::floor(d / 365.25) * 365.25 + 1.0;
}

double Ephemeris::greenwich_solar_seconds(double t) const {
  double alpha = sun_ra_from_ecliptic_lon(sun_ecliptic_lon(t));
  double theta = earth_rotation_angle(t);
  return frac((theta - alpha) / TWO_PI + 0.5) * c::DAY;
}

}  // namespace fts
