#pragma once
// Perturbation force models for orbit propagation (all SI, ECI frame unless noted).
#include "fts/atmosphere.hpp"
#include "fts/ephemeris.hpp"
#include "fts/gravity.hpp"
#include "fts/vec3.hpp"

namespace fts {

struct SatelliteParams {
  double drag_bc;  // Cd * A / m [m^2/kg]
  double srp_bc;   // Cr * A / m [m^2/kg]
};

// Third-body acceleration including the indirect term.
Vec3 third_body_accel(const Vec3& r, const Vec3& r_body, double gm);

// Conical shadow: 0 = umbra, 1 = full sun, linear in the penumbra.
// Returns 0 if the satellite is inside the Earth.
double shadow_factor(const Vec3& r_sat, const Vec3& r_sun);

Vec3 srp_accel(const Vec3& r_sat, const Vec3& r_sun, double srp_bc);

// Drag against an atmosphere co-rotating with the Earth.
Vec3 drag_accel(const Vec3& r, const Vec3& v, double rho, double drag_bc);

// Pointers may be null only for terms that are disabled: gravity and eph are always
// required; atm is required only if drag is on and sat.drag_bc > 0. The atmosphere
// (NRLMSISE-00) is not thread-safe: call accel from one thread only when drag is on.
struct OrbitForceModel {
  const GravityField* gravity;
  int degree;
  const Ephemeris* eph;
  const Atmosphere* atm;
  SatelliteParams sat;
  bool third_body = true, srp = true, drag = true;

  Vec3 accel(double t, const State6& s) const;
};

}  // namespace fts
