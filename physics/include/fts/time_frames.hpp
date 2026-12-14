#pragma once
#include "fts/vec3.hpp"

namespace fts {

// lat, lon in rad (lon in (-pi, pi]), h in m above WGS84 ellipsoid.
struct Geodetic {
  double lat, lon, h;
};

Geodetic ecef_to_geodetic(const Vec3& r_ecef);
Vec3 geodetic_to_ecef(const Geodetic& g);

Vec3 rot_z(const Vec3& v, double angle);
Vec3 eci_to_ecef(const Vec3& r, double theta);  // rot_z(r, -theta)
Vec3 ecef_to_eci(const Vec3& r, double theta);

// Non-leap year. Throws std::invalid_argument on an invalid date.
int day_of_year(int month, int day);

double sun_ra_from_ecliptic_lon(double lambda);

struct LaunchTime {
  int month;
  int day;
  double local_solar_hour;
  double site_lon;  // rad
};

struct WorldEpoch {
  double sun_lon0;
  double theta0;
  double moon_days0;
};

// Throws std::invalid_argument if the date is invalid or hour is outside [0, 24).
WorldEpoch make_world_epoch(const LaunchTime& t);

// Epoch whose time 0 corresponds to time dt of epoch e.
WorldEpoch shift_epoch(const WorldEpoch& e, double dt);

}  // namespace fts
