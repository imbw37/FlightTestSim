#include "taylor_maccoll.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace fts::d2 {
namespace {

struct State {
  double vr;  // radial velocity / V_max
  double vt;  // polar velocity / V_max (negative behind the shock, zero on the cone)
};

// Taylor-Maccoll ODE: vr' = vt,
// vt' = [vt^2 vr - A (2 vr + vt cot(theta))] / (A - vt^2),  A = (gamma-1)/2 (1 - vr^2 - vt^2).
inline State rhs(double theta, const State& s, double gm1h) {
  const double a2 = gm1h * (1.0 - s.vr * s.vr - s.vt * s.vt);
  const double cot = std::cos(theta) / std::sin(theta);
  const double num = s.vt * s.vt * s.vr - a2 * (2.0 * s.vr + s.vt * cot);
  const double den = a2 - s.vt * s.vt;
  return {s.vt, num / den};
}

// One Dormand-Prince 5(4) step. Returns the 5th-order solution; err receives the
// max-norm of the embedded error estimate.
inline State dp45(double theta, const State& s, double h, double gm1h, double& err) {
  const State k1 = rhs(theta, s, gm1h);
  const State k2 = rhs(theta + h / 5.0, {s.vr + h * (k1.vr / 5.0), s.vt + h * (k1.vt / 5.0)}, gm1h);
  const State k3 = rhs(theta + 3.0 * h / 10.0,
                       {s.vr + h * (3.0 / 40.0 * k1.vr + 9.0 / 40.0 * k2.vr),
                        s.vt + h * (3.0 / 40.0 * k1.vt + 9.0 / 40.0 * k2.vt)},
                       gm1h);
  const State k4 = rhs(theta + 4.0 * h / 5.0,
                       {s.vr + h * (44.0 / 45.0 * k1.vr - 56.0 / 15.0 * k2.vr + 32.0 / 9.0 * k3.vr),
                        s.vt + h * (44.0 / 45.0 * k1.vt - 56.0 / 15.0 * k2.vt + 32.0 / 9.0 * k3.vt)},
                       gm1h);
  const State k5 = rhs(theta + 8.0 * h / 9.0,
                       {s.vr + h * (19372.0 / 6561.0 * k1.vr - 25360.0 / 2187.0 * k2.vr +
                                    64448.0 / 6561.0 * k3.vr - 212.0 / 729.0 * k4.vr),
                        s.vt + h * (19372.0 / 6561.0 * k1.vt - 25360.0 / 2187.0 * k2.vt +
                                    64448.0 / 6561.0 * k3.vt - 212.0 / 729.0 * k4.vt)},
                       gm1h);
  const State k6 = rhs(theta + h,
                       {s.vr + h * (9017.0 / 3168.0 * k1.vr - 355.0 / 33.0 * k2.vr +
                                    46732.0 / 5247.0 * k3.vr + 49.0 / 176.0 * k4.vr -
                                    5103.0 / 18656.0 * k5.vr),
                        s.vt + h * (9017.0 / 3168.0 * k1.vt - 355.0 / 33.0 * k2.vt +
                                    46732.0 / 5247.0 * k3.vt + 49.0 / 176.0 * k4.vt -
                                    5103.0 / 18656.0 * k5.vt)},
                       gm1h);
  const State y{s.vr + h * (35.0 / 384.0 * k1.vr + 500.0 / 1113.0 * k3.vr + 125.0 / 192.0 * k4.vr -
                            2187.0 / 6784.0 * k5.vr + 11.0 / 84.0 * k6.vr),
                s.vt + h * (35.0 / 384.0 * k1.vt + 500.0 / 1113.0 * k3.vt + 125.0 / 192.0 * k4.vt -
                            2187.0 / 6784.0 * k5.vt + 11.0 / 84.0 * k6.vt)};
  const State k7 = rhs(theta + h, y, gm1h);
  const double e1 = 71.0 / 57600.0, e3 = -71.0 / 16695.0, e4 = 71.0 / 1920.0,
               e5 = -17253.0 / 339200.0, e6 = 22.0 / 525.0, e7 = -1.0 / 40.0;
  const double er =
      h * (e1 * k1.vr + e3 * k3.vr + e4 * k4.vr + e5 * k5.vr + e6 * k6.vr + e7 * k7.vr);
  const double et =
      h * (e1 * k1.vt + e3 * k3.vt + e4 * k4.vt + e5 * k5.vt + e6 * k6.vt + e7 * k7.vt);
  err = std::max(std::fabs(er), std::fabs(et));
  return y;
}

// Adaptive integration tolerance on the velocity components (V / V_max <= 1).
// Adaptive steps are needed: for weak shocks the post-shock state lies next to the
// singular line a^2 = vt^2 of the ODE, where a fixed step gives wrong cone angles.
constexpr double kTol = 1e-12;

}  // namespace

ConeFlow cone_flow_from_shock(double mach, double beta, double gamma) {
  if (!(mach > 1.0)) throw std::domain_error("cone_flow_from_shock: Mach must be > 1");
  const double mu = std::asin(1.0 / mach);
  ConeFlow out;
  out.shock_angle_rad = beta;
  out.surface_mach = mach;
  if (beta <= mu) return out;  // Mach wave: no deflection

  const double gm1h = 0.5 * (gamma - 1.0);
  const double sb = std::sin(beta);
  const double mn1sq = mach * mach * sb * sb;
  const double p21 = 1.0 + 2.0 * gamma / (gamma + 1.0) * (mn1sq - 1.0);
  const double mn2sq = (1.0 + gm1h * mn1sq) / (gamma * mn1sq - gm1h);
  const double tan_delta = 2.0 / std::tan(beta) * (mn1sq - 1.0) /
                           (mach * mach * (gamma + std::cos(2.0 * beta)) + 2.0);
  const double delta = std::atan(tan_delta);
  const double m2 = std::sqrt(mn2sq) / std::sin(beta - delta);
  const double v2 = std::sqrt(gm1h * m2 * m2 / (1.0 + gm1h * m2 * m2));

  State s{v2 * std::cos(beta - delta), -v2 * std::sin(beta - delta)};
  double theta = beta;
  const double hmax = beta / 100.0;
  double h = beta / 1000.0;
  bool found = false;
  for (int iter = 0; iter < 200000 && theta > 1e-10; ++iter) {
    h = std::min({h, hmax, 0.25 * theta});
    double err = 0.0;
    const State next = dp45(theta, s, -h, gm1h, err);
    if (!(err <= kTol)) {  // reject (also catches NaN)
      h *= (err > 0.0 && std::isfinite(err)) ? std::max(0.1, 0.9 * std::pow(kTol / err, 0.2)) : 0.1;
      continue;
    }
    if (next.vt >= 0.0) {
      // Zero crossing inside this step: Newton steps on vt(theta) from the last state
      // (regular region of the ODE, one DP5 step each).
      for (int k = 0; k < 5; ++k) {
        const double dvt = rhs(theta, s, gm1h).vt;
        const double dtheta = -s.vt / dvt;
        double e2 = 0.0;
        s = dp45(theta, s, dtheta, gm1h, e2);
        theta += dtheta;
      }
      found = true;
      break;
    }
    s = next;
    theta -= h;
    h *= (err > 0.0) ? std::min(5.0, 0.9 * std::pow(kTol / err, 0.2)) : 5.0;
  }
  if (!found) theta = 0.0;  // shock indistinguishable from a Mach wave

  const double vc = s.vr;
  const double mcsq = (vc * vc / (1.0 - vc * vc)) / gm1h;
  out.cone_angle_rad = theta;
  out.surface_mach = std::sqrt(mcsq);
  out.pressure_ratio =
      p21 * std::pow((1.0 + gm1h * m2 * m2) / (1.0 + gm1h * mcsq), gamma / (gamma - 1.0));
  out.cp = (out.pressure_ratio - 1.0) / (0.5 * gamma * mach * mach);
  return out;
}

ConeLimit max_cone_angle(double mach, double gamma) {
  if (!(mach > 1.0)) return {std::numbers::pi / 2, 0.0};
  const double mu = std::asin(1.0 / mach);
  // Golden-section search for the maximum of cone_angle(beta) on [mu, pi/2].
  const double g = 0.5 * (std::sqrt(5.0) - 1.0);
  double a = mu, b = 0.5 * std::numbers::pi - 1e-9;
  double c = b - g * (b - a), d = a + g * (b - a);
  double fc = cone_flow_from_shock(mach, c, gamma).cone_angle_rad;
  double fd = cone_flow_from_shock(mach, d, gamma).cone_angle_rad;
  while (b - a > 1e-10) {
    if (fc > fd) {
      b = d;
      d = c;
      fd = fc;
      c = b - g * (b - a);
      fc = cone_flow_from_shock(mach, c, gamma).cone_angle_rad;
    } else {
      a = c;
      c = d;
      fc = fd;
      d = a + g * (b - a);
      fd = cone_flow_from_shock(mach, d, gamma).cone_angle_rad;
    }
  }
  const double beta = 0.5 * (a + b);
  return {beta, cone_flow_from_shock(mach, beta, gamma).cone_angle_rad};
}

ConeFlow cone_flow(double mach, double cone_angle_rad, const ConeLimit& limit, double gamma) {
  if (!(mach > 1.0)) throw std::domain_error("cone_flow: Mach must be > 1");
  const double mu = std::asin(1.0 / mach);
  if (cone_angle_rad <= 0.0) return cone_flow_from_shock(mach, mu, gamma);
  if (cone_angle_rad > limit.cone_angle_rad + 1e-12)
    throw std::domain_error("cone_flow: shock detached (cone angle above attachment limit)");
  if (cone_angle_rad >= limit.cone_angle_rad)
    return cone_flow_from_shock(mach, limit.shock_angle_rad, gamma);

  // Brent root finding on f(beta) = cone_angle(beta) - target on the weak branch.
  auto f = [&](double beta) {
    return cone_flow_from_shock(mach, beta, gamma).cone_angle_rad - cone_angle_rad;
  };
  double a = mu, b = limit.shock_angle_rad;
  double fa = -cone_angle_rad, fb = limit.cone_angle_rad - cone_angle_rad;
  double c = a, fc = fa, dstep = b - a, e = dstep;
  for (int iter = 0; iter < 100; ++iter) {
    if ((fb > 0 && fc > 0) || (fb < 0 && fc < 0)) {
      c = a;
      fc = fa;
      dstep = e = b - a;
    }
    if (std::fabs(fc) < std::fabs(fb)) {
      a = b;
      b = c;
      c = a;
      fa = fb;
      fb = fc;
      fc = fa;
    }
    const double tol = 1e-14 + 1e-13 * std::fabs(b);
    const double m = 0.5 * (c - b);
    if (std::fabs(m) <= tol || fb == 0.0) break;
    if (std::fabs(e) >= tol && std::fabs(fa) > std::fabs(fb)) {
      double p, q, r;
      const double s = fb / fa;
      if (a == c) {
        p = 2.0 * m * s;
        q = 1.0 - s;
      } else {
        q = fa / fc;
        r = fb / fc;
        p = s * (2.0 * m * q * (q - r) - (b - a) * (r - 1.0));
        q = (q - 1.0) * (r - 1.0) * (s - 1.0);
      }
      if (p > 0) q = -q;
      p = std::fabs(p);
      if (2.0 * p < std::min(3.0 * m * q - std::fabs(tol * q), std::fabs(e * q))) {
        e = dstep;
        dstep = p / q;
      } else {
        dstep = m;
        e = m;
      }
    } else {
      dstep = m;
      e = m;
    }
    a = b;
    fa = fb;
    b += (std::fabs(dstep) > tol) ? dstep : (m > 0 ? tol : -tol);
    fb = f(b);
  }
  return cone_flow_from_shock(mach, b, gamma);
}

ConeFlow cone_flow(double mach, double cone_angle_rad, double gamma) {
  return cone_flow(mach, cone_angle_rad, max_cone_angle(mach, gamma), gamma);
}

double attachment_mach(double cone_angle_rad, double gamma, double mach_max) {
  if (cone_angle_rad <= 0.0) return 1.0;
  if (max_cone_angle(mach_max, gamma).cone_angle_rad < cone_angle_rad)
    throw std::domain_error("attachment_mach: cone too blunt for an attached shock");
  double lo = 1.0 + 1e-9, hi = mach_max;
  while (hi - lo > 1e-10 * hi) {
    const double mid = 0.5 * (lo + hi);
    if (max_cone_angle(mid, gamma).cone_angle_rad >= cone_angle_rad)
      hi = mid;
    else
      lo = mid;
  }
  return hi;
}

}  // namespace fts::d2
