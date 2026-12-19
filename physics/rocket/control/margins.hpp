#pragma once
// Stability margins of a frozen-time SISO loop (SPEC 9.3, step M):
//   L(s) = N(s) / D(s) e^{-sT}   (N, D real polynomials, ascending powers)
// - phase margin: at every gain crossover |L| = 1 the smallest phase change of either sign
//   that puts L on -1, i.e. 180 deg - |arg L|; the smallest over the crossovers [가정: either sign]
// - gain-reduction margin: at the crossings of the negative real axis with |L| > 1, by how
//   many dB the gain can fall before the closed loop goes unstable (smallest; only exists
//   for an open-loop unstable plant, M_alpha > 0 in the pitch loop)
// - gain-increase margin: at the crossings with |L| < 1, by how many dB it can rise
// - a type-0 loop (no free integrator, e.g. PD on an unstable plant) whose L(0) is negative real
//   counts as a crossing at w -> 0
// These are margins only if the closed loop is stable at the nominal gain; that is checked
// separately with the Routh-Hurwitz criterion on D(s)(1 + sT/2) + N(s)(1 - sT/2) (first-order
// Pade delay).
// Crossings are found on a log-spaced sweep and refined by bisection.
#include <vector>

#include "controller.hpp"

namespace fts::d3 {

struct LoopMargins {
  bool stable = false;          // closed loop at the nominal gain
  double phase_deg = 1e300;     // smallest phase margin (1e300: no gain crossover)
  double w_phase = 0;           // [rad/s]
  double gain_reduction_db = 1e300, w_gain_reduction = 0;
  double gain_increase_db = 1e300, w_gain_increase = 0;
  int gain_crossovers = 0, phase_crossovers = 0;
};

struct SweepOptions {
  double w_lo = 1e-3, w_hi = 1e5;  // [rad/s]
  int per_decade = 300;
};

LoopMargins loop_margins(const std::vector<double>& num, const std::vector<double>& den, double delay,
                         const SweepOptions& o = {});

// Routh-Hurwitz: true if every root of the polynomial (ascending powers) has a negative real
// part (a zero in the first column counts as not stable).
bool hurwitz_stable(const std::vector<double>& poly);

// Pitch loop of SPEC 9.3: L(s) = M_delta (kd s^2 + kp s + ki) e^{-sT} / [s (tau s + 1)(It s^2 + c s - M_alpha)]
// with the plant side `p` and actuator `tau` of the case and the gains `g` of the design.
LoopMargins pitch_loop_margins(const PlantCoefficients& p, double tau, const PitchGains& g, double delay,
                               const SweepOptions& o = {});
// arg L(jw) of the same loop in degrees, (-180, 180] (S1 reports it at the phase-margin crossover).
double pitch_loop_phase_deg(const PlantCoefficients& p, double tau, const PitchGains& g, double delay, double w);

}  // namespace fts::d3
