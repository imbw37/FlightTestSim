#pragma once
// Two-body orbit helpers for the D4 guidance experiment (SPEC 1.1, 1.3).
//   - osculating elements from a state with the formulas of SPEC 1.3 (a, e, i, apoapsis radius)
//   - state from classical elements (tests V2)
//   - Kepler propagation with universal variables (PEG gravity prediction "K", SPEC 5.2)
#include "fts/vec3.hpp"

namespace fts::d4 {

using fts::Vec3;

inline constexpr double kMu = 3.986004415e14;  // decision 0001 [m^3/s^2]
inline constexpr double kRref = 6378137.0;     // altitude reference radius (SPEC 1.1, S1) [m]

struct TwoBody {
  double a = 0;      // semi-major axis 1/(2/|r| - |v|^2/mu) [m]
  double e = 0;      // |((v^2 - mu/r) r - (r.v) v)| / mu
  double i = 0;      // acos(h_z / |h|) [rad]
  double r_apo = 0;  // a (1 + e) [m] (elliptic orbits)
  double r_peri = 0; // a (1 - e) [m]
  double energy = 0; // v^2/2 - mu/r [J/kg]
  Vec3 h;            // r x v
};
TwoBody two_body(const Vec3& r, const Vec3& v, double mu = kMu);

// Classical elements (angles in rad) -> state.
struct Classical {
  double a, e, i, raan, argp, nu;  // nu: true anomaly
};
void elements_to_state(const Classical& el, double mu, Vec3* r, Vec3* v);

// Two-body propagation over dt (any sign) with universal variables (Newton on chi, Stumpff
// functions). Returns false if the iteration did not converge.
bool kepler_propagate(const Vec3& r0, const Vec3& v0, double dt, double mu, Vec3* r, Vec3* v);

}  // namespace fts::d4
