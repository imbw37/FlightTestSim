#pragma once
// Thrust integrals of the multi-phase PEG (SPEC 5.2, REFERENCES R§1.1 (a)-(d)).
// A phase is either a constant-thrust burn (vacuum thrust F, mass flow mdot, start mass m0,
// length t_b) or a coast (no thrust, length t_c). Time is measured from "now" (t = 0) to the
// end of the last phase (t_go). With the thrust acceleration a(t):
//   L = int a dt, J = int a t dt, H = int a t^2 dt,
//   S = int_0^tgo int_0^t a ds dt, Q = int int a s ds dt, P = int int a s^2 ds dt.
// thrust_integrals() is the closed form of R§1.1 (d) (step 1 per phase, step 2 accumulation,
// sign of Q checked with S16), with the coast handled where it occurs in the list (S += L t_c,
// Q += J t_c, P += H t_c, the running H being T J - Q at the phase start T).
#include <vector>

namespace fts::d4 {

struct Phase {
  bool burn = true;
  double thrust = 0;   // [N] (burn)
  double mdot = 0;     // [kg/s] (burn)
  double m0 = 0;       // mass at the phase start [kg] (burn)
  double length = 0;   // t_b or t_c [s]
  int stage = -1;      // vehicle stage of a burn (bookkeeping only)
  double vex() const { return thrust / mdot; }
  double tau() const { return m0 / mdot; }
};

struct ThrustIntegrals {
  double L = 0, J = 0, S = 0, Q = 0, P = 0, H = 0, tgo = 0;
};

ThrustIntegrals thrust_integrals(const std::vector<Phase>& phases);

// Velocity gain of a constant-thrust burn of length t_b, and the length for a velocity gain.
double burn_dv(const Phase& p, double tb);
double burn_time(const Phase& p, double dv);

}  // namespace fts::d4
