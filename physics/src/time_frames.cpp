#include "fts/time_frames.hpp"

#include <cmath>
#include <stdexcept>

#include "fts/constants.hpp"

namespace fts {

namespace {
constexpr double kE2 = c::WGS84_F * (2.0 - c::WGS84_F);
double prime_vertical(double sin_lat) {
  return c::WGS84_A / std::sqrt(1.0 - kE2 * sin_lat * sin_lat);
}
}  // namespace

Vec3 geodetic_to_ecef(const Geodetic& g) {
  double s = std::sin(g.lat), co = std::cos(g.lat);
  double n = prime_vertical(s);
  return {(n + g.h) * co * std::cos(g.lon), (n + g.h) * co * std::sin(g.lon),
          (n * (1.0 - kE2) + g.h) * s};
}

Geodetic ecef_to_geodetic(const Vec3& r) {
  double p = std::hypot(r.x, r.y);
  double lon = std::atan2(r.y, r.x);
  double lat = std::atan2(r.z, p * (1.0 - kE2));
  for (int i = 0; i < 6; ++i) {
    double s = std::sin(lat);
    double n = prime_vertical(s);
    lat = std::atan2(r.z + kE2 * n * s, p);
  }
  double s = std::sin(lat), co = std::cos(lat);
  double n = prime_vertical(s);
  double h = p * co + (r.z + kE2 * n * s) * s - n;
  return {lat, lon, h};
}

Vec3 rot_z(const Vec3& v, double angle) {
  double cs = std::cos(angle), sn = std::sin(angle);
  return {cs * v.x - sn * v.y, sn * v.x + cs * v.y, v.z};
}

Vec3 eci_to_ecef(const Vec3& r, double theta) { return rot_z(r, -theta); }
Vec3 ecef_to_eci(const Vec3& r, double theta) { return rot_z(r, theta); }

int day_of_year(int month, int day) {
  static const int days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  if (month < 1 || month > 12) throw std::invalid_argument("잘못된 month 값입니다");
  if (day < 1 || day > days[month - 1]) throw std::invalid_argument("잘못된 day 값입니다");
  int doy = day;
  for (int m = 0; m < month - 1; ++m) doy += days[m];
  return doy;
}

double sun_ra_from_ecliptic_lon(double lambda) {
  return std::atan2(std::cos(c::OBLIQUITY_RAD) * std::sin(lambda), std::cos(lambda));
}

WorldEpoch make_world_epoch(const LaunchTime& t) {
  int doy = day_of_year(t.month, t.day);
  if (!(t.local_solar_hour >= 0.0 && t.local_solar_hour < 24.0))
    throw std::invalid_argument("hour는 0 이상 24 미만이어야 합니다");
  double ut0 = t.local_solar_hour - (t.site_lon / c::DEG) / 15.0;
  WorldEpoch e;
  e.sun_lon0 = 2.0 * c::PI * (doy - 80 + ut0 / 24.0) / 365.25;
  e.theta0 = sun_ra_from_ecliptic_lon(e.sun_lon0) - t.site_lon +
             2.0 * c::PI * (t.local_solar_hour - 12.0) / 24.0;
  e.moon_days0 = 365.5 + (doy - 1) + ut0 / 24.0;
  return e;
}

WorldEpoch shift_epoch(const WorldEpoch& e, double dt) {
  WorldEpoch s = e;
  s.sun_lon0 += 2.0 * c::PI * dt / (c::SIDEREAL_YEAR_DAYS * c::DAY);
  s.theta0 += c::OMEGA_EARTH * dt;
  s.moon_days0 += dt / c::DAY;
  return s;
}

}  // namespace fts
