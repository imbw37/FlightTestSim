#pragma once
// Launch direction (SPEC 3.4, REFERENCES R§5.2) and the target plane of the PEG (SPEC 5.2, 5.3).
#include <stdexcept>

#include "fts/vec3.hpp"

namespace fts::d4 {

using fts::Vec3;

struct LaunchDirection {
  double sigma_inertial = 0;  // Sigma_I [rad], from north towards east
  double psi = 0;             // Earth-fixed azimuth [rad], from north towards east
};

// sin Sigma_I = cos i / cos phi_c (north solution; the south solution is 180 deg - Sigma_I),
// tan psi = (V_T sin Sigma_I - V_e) / (V_T cos Sigma_I), V_e = omega_E R_site cos phi_c.
// phi_c: geocentric latitude of the site. Throws std::invalid_argument outside
// |phi_c| <= i <= 180 deg - |phi_c| (SPEC 3.4, user decision 6); the asin argument is clipped
// to [-1, 1] only for rounding (|excess| <= 1e-12).
LaunchDirection launch_direction(double phi_c, double inclination, double v_t, double r_site, bool south);

// Unit normal n of the plane with inclination `inc` (n_z = cos inc) through the position r,
// closest to the reference normal h_ref (the current orbit normal). ok = false if no such
// plane exists (|latitude of r| > inc); then the plane through r closest in inclination is
// returned.
Vec3 plane_normal(const Vec3& r, double inc, const Vec3& h_ref, bool* ok = nullptr);

}  // namespace fts::d4
