#include "controller.hpp"

#include <algorithm>
#include <cmath>

namespace fts::d3 {

GimbalRate gimbal_rate(double delta, double cmd, const GimbalLimits& g) {
  GimbalRate r;
  const double want = (cmd - delta) / g.tau;
  r.rate_saturated = std::fabs(want) > g.rate_max;
  r.rate = clampd(want, -g.rate_max, g.rate_max);
  r.angle_saturated = std::fabs(delta) >= g.angle_max;
  if ((delta >= g.angle_max && r.rate > 0) || (delta <= -g.angle_max && r.rate < 0)) r.rate = 0;  // stop
  return r;
}

double design_wn(const ControlDesign& d, const PlantCoefficients& p) {
  const double lam = p.m_alpha > 0 ? std::sqrt(p.m_alpha / p.it) : 0.0;
  return std::max(d.wn_min, d.wn_aero_ratio * lam);
}

PitchGains design_pitch(const PlantCoefficients& p, double wn, double zeta, double tau,
                        double integral_ratio) {
  // (tau s + 1)(It s^2 + c s - M_a) s + M_d (kd s^2 + kp s + ki) = 0, divided by tau It, equals
  // (s^2 + 2 z w s + w^2)(s + p_i)(s + p3). With p_i = 0 the factor s cancels (PD).
  PitchGains g;
  g.wn = wn;
  g.zeta = zeta;
  g.lambda_aero = p.m_alpha > 0 ? std::sqrt(p.m_alpha / p.it) : 0.0;
  g.pi = integral_ratio * wn;
  g.p3 = 1.0 / tau + p.c_damp / p.it - 2.0 * zeta * wn - g.pi;
  if (p.m_delta <= 0) return g;
  const double w2 = wn * wn, a = 2.0 * zeta * wn, ti = tau * p.it;
  g.kd = (ti * (w2 + a * (g.pi + g.p3) + g.pi * g.p3) - p.c_damp + tau * p.m_alpha) / p.m_delta;
  g.kp = (ti * (w2 * (g.pi + g.p3) + a * g.pi * g.p3) + p.m_alpha) / p.m_delta;
  g.ki = ti * w2 * g.pi * g.p3 / p.m_delta;
  return g;
}

Vec3 thruster_torque(const Vec3& e, const Vec3& edot, const Diag3& I, double wn, double zeta,
                     const Vec3& tmax, bool roll, bool pitch_yaw, bool* saturated) {
  const double k1 = wn * wn, k2 = 2.0 * zeta * wn;
  Vec3 t{I.x * (k1 * e.x + k2 * edot.x), I.y * (k1 * e.y + k2 * edot.y), I.z * (k1 * e.z + k2 * edot.z)};
  bool sat = false;
  auto lim = [&](double v, double m, bool on) {
    if (!on) return 0.0;
    if (std::fabs(v) > m) sat = true;
    return clampd(v, -m, m);
  };
  t = {lim(t.x, tmax.x, roll), lim(t.y, tmax.y, pitch_yaw), lim(t.z, tmax.z, pitch_yaw)};
  if (saturated) *saturated = sat;
  return t;
}

}  // namespace fts::d3
