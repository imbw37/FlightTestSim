#include "fts/forces.hpp"

#include <cmath>

#include "fts/constants.hpp"
#include "fts/time_frames.hpp"

namespace fts {

Vec3 third_body_accel(const Vec3& r, const Vec3& r_body, double gm) {
  Vec3 d = r_body - r;
  double dn = norm(d), bn = norm(r_body);
  return gm * (d / (dn * dn * dn) - r_body / (bn * bn * bn));
}

double shadow_factor(const Vec3& r_sat, const Vec3& r_sun) {
  double rn = norm(r_sat);
  if (rn <= c::WGS84_A) return 0.0;
  Vec3 to_sun = r_sun - r_sat;
  double ds = norm(to_sun);
  double ts = std::asin(c::R_SUN / ds);
  double te = std::asin(c::WGS84_A / rn);
  Vec3 a = -r_sat;
  double th = std::atan2(norm(cross(a, to_sun)), dot(a, to_sun));
  if (th >= te + ts) return 1.0;
  if (th <= te - ts) return 0.0;
  return (th - (te - ts)) / (2.0 * ts);
}

Vec3 srp_accel(const Vec3& r_sat, const Vec3& r_sun, double srp_bc) {
  Vec3 d = r_sun - r_sat;
  double dn = norm(d);
  double s = c::AU / dn;
  double nu = shadow_factor(r_sat, r_sun);
  return (-c::P_SUN * srp_bc * s * s * nu / dn) * d;
}

Vec3 drag_accel(const Vec3& r, const Vec3& v, double rho, double drag_bc) {
  Vec3 vrel{v.x + c::OMEGA_EARTH * r.y, v.y - c::OMEGA_EARTH * r.x, v.z};
  return (-0.5 * rho * drag_bc * norm(vrel)) * vrel;
}

Vec3 OrbitForceModel::accel(double t, const State6& s) const {
  double theta = eph->earth_rotation_angle(t);
  Vec3 a = ecef_to_eci(gravity->accel_ecef(eci_to_ecef(s.r, theta), degree), theta);
  if (third_body || (srp && sat.srp_bc > 0.0)) {
    Vec3 sun = eph->sun_position(t);
    if (third_body) {
      a += third_body_accel(s.r, sun, c::GM_SUN);
      a += third_body_accel(s.r, eph->moon_position(t), c::GM_MOON);
    }
    if (srp && sat.srp_bc > 0.0) a += srp_accel(s.r, sun, sat.srp_bc);
  }
  if (drag && sat.drag_bc > 0.0) a += drag_accel(s.r, s.v, atm->at(t, s.r).rho, sat.drag_bc);
  return a;
}

}  // namespace fts
