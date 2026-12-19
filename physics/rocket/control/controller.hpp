#pragma once
// Attitude control (SPEC sections 5-6): gimbal actuator, scheduled PD gains for the gimbal
// (pitch/yaw while an engine burns) and the saturating PD torque law of the thrusters
// (roll always; pitch/yaw while no engine burns).
#include "d3_math.hpp"

namespace fts::d3 {

// Gimbal actuator (SPEC 5): delta' = clamp((delta_c - delta)/tau, +-rate_max); the angle limit
// is a stop on the actual angle (at |delta| = angle_max the outward rate is zero). The
// command is not clipped first.
struct GimbalLimits {
  double tau = 0.05;        // actual actuator time constant [s] (the design uses ControlDesign::design_tau)
  double rate_max = 1e9;    // [rad/s]
  double angle_max = 1e9;   // [rad], per axis [가정]
};

struct GimbalRate {
  double rate = 0;
  bool angle_saturated = false;  // the actual angle is at the stop
  bool rate_saturated = false;   // the lag asks for more than the rate limit
};
GimbalRate gimbal_rate(double delta, double delta_cmd, const GimbalLimits& g);

// Pitch-plane plant used for the gain design: It theta'' = M_alpha theta - c theta' + M_delta delta,
// tau delta' + delta = delta_c (theta ~ alpha: the flight-path angle is slow).
struct PlantCoefficients {
  double it = 0;       // transverse inertia [kg m^2]
  double m_delta = 0;  // F l_p [N m / rad]
  double m_alpha = 0;  // aerodynamic moment slope [N m / rad], > 0 unstable
  double c_damp = 0;   // total damping [N m s / rad] (aero + variable-mass terms)
};

struct ControlDesign {
  double zeta = 0.7;           // closed-loop damping ratio (dominant pair)
  double wn_min = 1.5;         // [rad/s] floor of the natural frequency
  double wn_aero_ratio = 2.0;  // wn >= ratio * sqrt(M_alpha / It)
  double integral_ratio = 0.25;  // integral pole p_i = ratio * wn (0 = PD only)
  double design_tau = 0.05;    // actuator time constant assumed by the pole placement [s] (SPEC 5)
  double rcs_wn = 2.0, rcs_zeta = 0.7;  // thruster PD (torque = I (wn^2 e + 2 zeta wn e'))
};

// Pole placement with the actuator lag included: closed loop
// (s^2 + 2 zeta wn s + wn^2)(s + p_i)(s + p3), p3 = 1/tau + c/It - 2 zeta wn - p_i
// (PD: no p_i factor). delta_c = kp e + kd e' + u_i, u_i' = ki e
// (e: attitude error, e' = w_cmd - w).
struct PitchGains {
  double wn = 0, zeta = 0, p3 = 0, pi = 0, kp = 0, kd = 0, ki = 0, lambda_aero = 0;
};
double design_wn(const ControlDesign& d, const PlantCoefficients& p);
PitchGains design_pitch(const PlantCoefficients& p, double wn, double zeta, double tau,
                        double integral_ratio = 0.0);

// Saturating PD torque, per axis. `active` selects the axes (x roll, y pitch, z yaw).
Vec3 thruster_torque(const Vec3& e, const Vec3& edot, const Diag3& inertia, double wn, double zeta,
                     const Vec3& tmax, bool roll, bool pitch_yaw, bool* saturated = nullptr);

}  // namespace fts::d3
