#pragma once
// Taylor-Maccoll solver for supersonic flow past a sharp cone at zero incidence.
// Perfect gas; gamma defaults to 1.4 (MODEL.md section 4.3).
//
// Method: oblique-shock jump at the given shock angle, then the Taylor-Maccoll ODE
// (velocity components nondimensionalised by V_max) is integrated with an adaptive
// Dormand-Prince 5(4) scheme (tolerance 1e-12) from the shock towards the body until the
// polar velocity component vanishes (located by Newton steps); the surface pressure
// follows from the isentropic relation behind the shock. Adaptive steps are needed for
// weak shocks, whose post-shock state lies next to the singular line a^2 = v_theta^2.

namespace fts::d2 {

struct ConeFlow {
  double shock_angle_rad = 0;  // beta
  double cone_angle_rad = 0;   // half-angle of the cone that produces this shock
  double surface_mach = 0;     // Mach number on the cone surface
  double pressure_ratio = 1;   // p_cone / p_inf
  double cp = 0;               // (p_cone - p_inf) / q_inf
};

// Integrates the cone flow behind a shock of angle beta. Returns cone_angle 0 (and cp 0)
// for beta at or below the Mach angle.
ConeFlow cone_flow_from_shock(double mach, double shock_angle_rad, double gamma = 1.4);

struct ConeLimit {
  double shock_angle_rad;  // shock angle at the attachment limit
  double cone_angle_rad;   // largest cone half-angle with an attached shock
};

// Largest cone half-angle with an attached shock at this Mach number (maximum of
// cone_angle(beta) over beta, found by golden-section search).
ConeLimit max_cone_angle(double mach, double gamma = 1.4);

// Weak (attached) solution for a cone of the given half-angle.
// Throws std::domain_error if the shock is detached (cone angle above the limit).
ConeFlow cone_flow(double mach, double cone_angle_rad, double gamma = 1.4);

// Same as cone_flow(), but with the attachment limit already known (avoids recomputing it).
ConeFlow cone_flow(double mach, double cone_angle_rad, const ConeLimit& limit,
                   double gamma = 1.4);

// Smallest Mach number at which a cone of the given half-angle has an attached shock
// (bisection on max_cone_angle(M) = cone angle). Searches 1 < M <= mach_max.
double attachment_mach(double cone_angle_rad, double gamma = 1.4, double mach_max = 50.0);

}  // namespace fts::d2
