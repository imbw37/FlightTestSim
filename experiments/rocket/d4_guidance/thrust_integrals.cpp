#include "thrust_integrals.hpp"

#include <cmath>

namespace fts::d4 {

namespace {
constexpr double kSeriesLimit = 0.1;  // t_b/tau below which the series form is used
}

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
    double Li, Ji, Si, Qi, Pi;
    const double x = tb / tau;
    if (x >= kSeriesLimit) {
      Li = -vex * std::log((tau - tb) / tau);
      Ji = Li * tau - vex * tb;
      Si = -Ji + tb * Li;
      Qi = Si * (tau + T) - 0.5 * vex * tb * tb;
      Pi = Qi * (tau + T) - 0.5 * vex * tb * tb * (tb / 3.0 + T);
    } else {
      // Short burn: the same closed forms as power series in x = t_b/tau (1/(tau-u) =
      // sum u^n/tau^(n+1)); the closed forms lose digits by cancellation when x is small
      // (V1: P of a 0.7 s burn). With u from the phase start:
      //   I_k = int a u^k du = v sum t_b^(n+k+1) / ((n+k+1) tau^(n+1))
      //   B_k = int a u^k (t_b - u) du = v sum t_b^(n+k+2) / ((n+k+1)(n+k+2) tau^(n+1))
      //   L_i = I_0, J_i = I_1, S_i = B_0, Q_i = T B_0 + B_1, P_i = T^2 B_0 + 2 T B_1 + B_2
      double I0 = 0, I1 = 0, B0 = 0, B1 = 0, B2 = 0, xn = 1.0;  // xn = x^n
      for (int n = 0; n < 60; ++n) {
        const double cn = xn / tau;  // tb^n / tau^(n+1)
        I0 += cn * tb / (n + 1.0);
        I1 += cn * tb * tb / (n + 2.0);
        B0 += cn * tb * tb / ((n + 1.0) * (n + 2.0));
        B1 += cn * tb * tb * tb / ((n + 2.0) * (n + 3.0));
        B2 += cn * tb * tb * tb * tb / ((n + 3.0) * (n + 4.0));
        xn *= x;
        if (xn < 1e-18) break;
      }
      Li = vex * I0;
      Ji = vex * I1;
      Si = vex * B0;
      Qi = vex * (T * B0 + B1);
      Pi = vex * (T * T * B0 + 2.0 * T * B1 + B2);
    }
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
