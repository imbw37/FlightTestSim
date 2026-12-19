#include "azimuth.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "fts/constants.hpp"

namespace fts::d4 {

LaunchDirection launch_direction(double phi_c, double inc, double v_t, double r_site, bool south) {
  const double pi = std::numbers::pi;
  const double lat = std::fabs(phi_c);
  if (!(inc >= lat - 1e-12 && inc <= pi - lat + 1e-12))
    throw std::invalid_argument("inclination outside |phi_c| <= i <= 180 deg - |phi_c| (SPEC 3.4)");
  double s = std::cos(inc) / std::cos(phi_c);
  if (std::fabs(s) > 1.0) {
    if (std::fabs(s) - 1.0 > 1e-12) throw std::invalid_argument("launch azimuth: |sin Sigma_I| > 1");
    s = s > 0 ? 1.0 : -1.0;
  }
  LaunchDirection d;
  d.sigma_inertial = std::asin(s);
  if (south) d.sigma_inertial = pi - d.sigma_inertial;
  const double ve = c::OMEGA_EARTH * r_site * std::cos(phi_c);
  d.psi = std::atan2(v_t * std::sin(d.sigma_inertial) - ve, v_t * std::cos(d.sigma_inertial));
  return d;
}

Vec3 plane_normal(const Vec3& r, double inc, const Vec3& h_ref, bool* ok) {
  const Vec3 u = normalized(r);
  Vec3 e1 = h_ref - dot(h_ref, u) * u;
  if (norm(e1) < 1e-12 * norm(h_ref)) {  // reference normal along r: any perpendicular
    e1 = cross(u, Vec3{0, 0, 1});
    if (norm(e1) < 1e-12) e1 = cross(u, Vec3{1, 0, 0});
  }
  e1 = normalized(e1);
  const Vec3 e2 = cross(u, e1);
  const double A = e1.z, B = e2.z, R = std::hypot(A, B), c = std::cos(inc);
  const double phi0 = std::atan2(B, A);
  double th;
  bool good = true;
  if (R <= 0 || std::fabs(c) > R) {
    good = false;
    th = c >= 0 ? phi0 : phi0 + std::numbers::pi;
  } else {
    const double d = std::acos(std::clamp(c / R, -1.0, 1.0));
    const double t1 = phi0 + d, t2 = phi0 - d;
    th = std::cos(t1) >= std::cos(t2) ? t1 : t2;  // closest to h_ref
  }
  if (ok) *ok = good;
  return normalized(std::cos(th) * e1 + std::sin(th) * e2);
}

}  // namespace fts::d4
