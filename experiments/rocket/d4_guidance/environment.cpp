#include "environment.hpp"

#include <algorithm>
#include <cmath>

#include "fts/constants.hpp"
#include "orbit.hpp"

namespace fts::d4 {

Vec3 gravity_j2(const Vec3& r, double mu, double j2, double re) {
  const double r2 = dot(r, r), rn = std::sqrt(r2);
  Vec3 g = (-mu / (r2 * rn)) * r;
  if (j2 != 0) {
    const double k = 1.5 * j2 * mu * re * re / (r2 * r2 * rn);
    const double zz = 5.0 * r.z * r.z / r2;
    g += k * Vec3{r.x * (zz - 1.0), r.y * (zz - 1.0), r.z * (zz - 3.0)};
  }
  return g;
}

Vec3 AnalyticEnvironment::gravity(double /*t*/, const Vec3& r) const {
  return gravity_j2(r, kMu, c_.j2, c_.re_gravity);
}

double AnalyticEnvironment::altitude(double /*t*/, const Vec3& r) const { return norm(r) - c_.radius; }

AtmosphereState AnalyticEnvironment::atmosphere(double t, const Vec3& r) const {
  AtmosphereState a{0.0, c_.temperature, 0.0, std::sqrt(1.4 * 287.05 * c_.temperature)};
  if (!c_.atmosphere) return a;
  const double h = altitude(t, r);
  a.rho = c_.rho0 * std::exp(-std::max(h, 0.0) / c_.scale_height);
  a.pressure = a.rho * 287.05 * c_.temperature;
  return a;
}

double AnalyticEnvironment::earth_angle(double t) const { return c_.rotating ? c::OMEGA_EARTH * t : 0.0; }

Vec3 AnalyticEnvironment::site_position(double t, double h) const {
  const double rr = c_.radius + h, th = earth_angle(t) + c_.site_lon;
  return {rr * std::cos(c_.site_lat) * std::cos(th), rr * std::cos(c_.site_lat) * std::sin(th),
          rr * std::sin(c_.site_lat)};
}

LocalFrame AnalyticEnvironment::site_frame(double t) const {
  const double th = earth_angle(t) + c_.site_lon, cl = std::cos(c_.site_lat), sl = std::sin(c_.site_lat);
  const double co = std::cos(th), so = std::sin(th);
  return {{cl * co, cl * so, sl}, {-so, co, 0.0}, {-sl * co, -sl * so, cl}};
}

}  // namespace fts::d4
