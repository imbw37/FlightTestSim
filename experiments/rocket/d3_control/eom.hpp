#pragma once
// Equations of motion (SPEC sections 1-2): state layout, the variable-mass rotation
// equation and a fixed-step RK4 helper.
//
// Rotation (body axes, about the CG C):
//   I w' = M_ext - w x (I w) - Idot w - mdot r_e x (w x r_e) - mdot diag(Re^2/2, Re^2/4, Re^2/4) w
// with mdot > 0 the outflow, r_e the vector from C to the nozzle exit centre, Re the exit
// radius, Idot the body-frame derivative of the central inertia (NASA TR R-110 A5,
// NASA/CR-1998-208246 eq. 4.11-4.13, NASA CR-1528 eq. 25). The thrust moment is in M_ext.
#include "d3_math.hpp"
#include "mass_model.hpp"

namespace fts::d3 {

struct State {
  double t = 0;
  Vec3 r, v;        // ECI position of the CG [m], velocity [m/s]
  Quat q;           // body -> ECI
  Vec3 w;           // body angular velocity w.r.t. ECI, body axes [rad/s]
  PropArray prop{};  // propellant per stage [kg]
  double gp = 0, gy = 0;  // actual gimbal angles (pitch, yaw) [rad]
  Vec3 aux;         // extra integrated vector (tests: exhaust angular momentum)
};

struct StateDot {
  Vec3 r, v;
  Quat q;
  Vec3 w;
  PropArray prop{};
  double gp = 0, gy = 0;
  Vec3 aux;
};

// y + h k (time advanced by h)
State advance(const State& y, const StateDot& k, double h);
StateDot combine4(const StateDot& k1, const StateDot& k2, const StateDot& k3, const StateDot& k4);

struct RotationTerms {
  Diag3 inertia;      // Ix, It, It
  Diag3 inertia_dot;  // body-frame derivative
  double mdot = 0;    // outflow [kg/s] (> 0 while burning)
  Vec3 r_exit;        // C -> nozzle exit centre, body axes
  double exit_radius = 0;
};

// Individual moments (body axes) for reporting.
struct RotationMoments {
  Vec3 gyro;        // -w x (I w)
  Vec3 idot;        // -Idot w
  Vec3 jet_point;   // -mdot r_e x (w x r_e)
  Vec3 jet_exit;    // -mdot diag(Re^2/2, Re^2/4, Re^2/4) w
};

RotationMoments rotation_moments(const Vec3& w, const RotationTerms& rt);
Vec3 angular_acceleration(const Vec3& w, const Vec3& m_ext, const RotationTerms& rt);

// Pitch damping coefficient of the variable-mass terms [N m s/rad] (positive = damping):
// c = Idot_t + mdot (l_e^2 + R_e^2/4) with Idot_t = -mdot dIt/dm_p (idot / jet switch the two
// parts). Used by the gain design and the margins (Flight::compute_plant_coefficients); J2 tests it.
double mass_flow_pitch_damping(double mdot, double dit_dmp, double l_exit, double r_exit, bool idot = true,
                               bool jet = true);

// q' = 1/2 q (0, w)
Quat quaternion_rate(const Quat& q, const Vec3& w);

// Attitude error of SPEC 6: small-angle vector e = 2 sign(q0) q_vec of q_e = q^-1 q_cmd
// (rotation from the body to the command frame, body axes).
Vec3 attitude_error(const Quat& q, const Quat& q_cmd);
// Full error angle [rad] (0..pi).
double attitude_error_angle(const Quat& q, const Quat& q_cmd);

}  // namespace fts::d3
