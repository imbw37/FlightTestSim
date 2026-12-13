#include "thrust_integrals.hpp"

#include <cmath>

namespace fts::d4 {

double burn_dv(const Phase& p, double tb) { return -p.vex() * std::log((p.tau() - tb) / p.tau()); }

double burn_time(const Phase& p, double dv) { return p.tau() * (1.0 - std::exp(-dv / p.vex())); }

ThrustIntegrals thrust_integrals(const std::vector<Phase>& phases) {
  ThrustIntegrals c;  // running totals over the phases so far
  double T = 0;       // start time of the current phase (t_go,i-1)
  for (const Phase& p : phases) {
    const double tb = p.length;
    if (!p.burn) {  // coast: no thrust, only the double integrals grow
      const double H = T * c.J - c.Q;
      c.S += c.L * tb;
      c.Q += c.J * tb;
      c.P += H * tb;
      T += tb;
      continue;
    }
    const double vex = p.vex(), tau = p.tau();
    // step 1: the phase alone (R§1.1 (d), constant thrust)
    const double Li = -vex * std::log((tau - tb) / tau);
    double Ji = Li * tau - vex * tb;
    double Si = -Ji + tb * Li;
    double Qi = Si * (tau + T) - 0.5 * vex * tb * tb;
    double Pi = Qi * (tau + T) - 0.5 * vex * tb * tb * (tb / 3.0 + T);
    // step 2: shift to the global time origin and add the earlier phases' integrals
    const double Hprev = T * c.J - c.Q;
    Ji += Li * T;
    Si += c.L * tb;
    Qi += c.J * tb;
    Pi += Hprev * tb;
    c.L += Li;
    c.J += Ji;
    c.S += Si;
    c.Q += Qi;
    c.P += Pi;
    T += tb;
  }
  c.tgo = T;
  c.H = T * c.J - c.Q;
  return c;
}

}  // namespace fts::d4
