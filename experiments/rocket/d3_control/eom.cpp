#include "eom.hpp"

#include <cmath>

namespace fts::d3 {

State advance(const State& y, const StateDot& k, double h) {
  State o = y;
  o.t = y.t + h;
  o.r = y.r + h * k.r;
  o.v = y.v + h * k.v;
  o.q = qadd(y.q, qscale(k.q, h));
  o.w = y.w + h * k.w;
  for (int i = 0; i < kMaxStages; ++i) o.prop[i] = y.prop[i] + h * k.prop[i];
  o.gp = y.gp + h * k.gp;
  o.gy = y.gy + h * k.gy;
  o.aux = y.aux + h * k.aux;
  return o;
}

StateDot combine4(const StateDot& a, const StateDot& b, const StateDot& c, const StateDot& d) {
  auto mix = [](double p, double q, double r, double s) { return (p + 2.0 * q + 2.0 * r + s) / 6.0; };
  auto mixv = [&](const Vec3& p, const Vec3& q, const Vec3& r, const Vec3& s) {
    return Vec3{mix(p.x, q.x, r.x, s.x), mix(p.y, q.y, r.y, s.y), mix(p.z, q.z, r.z, s.z)};
  };
  StateDot o;
  o.r = mixv(a.r, b.r, c.r, d.r);
  o.v = mixv(a.v, b.v, c.v, d.v);
  o.q = {mix(a.q.w, b.q.w, c.q.w, d.q.w), mix(a.q.x, b.q.x, c.q.x, d.q.x),
         mix(a.q.y, b.q.y, c.q.y, d.q.y), mix(a.q.z, b.q.z, c.q.z, d.q.z)};
  o.w = mixv(a.w, b.w, c.w, d.w);
  for (int i = 0; i < kMaxStages; ++i) o.prop[i] = mix(a.prop[i], b.prop[i], c.prop[i], d.prop[i]);
  o.gp = mix(a.gp, b.gp, c.gp, d.gp);
  o.gy = mix(a.gy, b.gy, c.gy, d.gy);
  o.aux = mixv(a.aux, b.aux, c.aux, d.aux);
  return o;
}

RotationMoments rotation_moments(const Vec3& w, const RotationTerms& rt) {
  RotationMoments m;
  m.gyro = -cross(w, mul(rt.inertia, w));
  m.idot = -mul(rt.inertia_dot, w);
  m.jet_point = -rt.mdot * cross(rt.r_exit, cross(w, rt.r_exit));
  const double re2 = rt.exit_radius * rt.exit_radius;
  m.jet_exit = -rt.mdot * Vec3{re2 / 2.0 * w.x, re2 / 4.0 * w.y, re2 / 4.0 * w.z};
  return m;
}

Vec3 angular_acceleration(const Vec3& w, const Vec3& m_ext, const RotationTerms& rt) {
  const RotationMoments m = rotation_moments(w, rt);
  const Vec3 tot = m_ext + m.gyro + m.idot + m.jet_point + m.jet_exit;
  return {tot.x / rt.inertia.x, tot.y / rt.inertia.y, tot.z / rt.inertia.z};
}

Quat quaternion_rate(const Quat& q, const Vec3& w) {
  return qscale(q * Quat{0.0, w.x, w.y, w.z}, 0.5);
}

Vec3 attitude_error(const Quat& q, const Quat& q_cmd) {
  const Quat e = conj(q) * q_cmd;
  const double s = e.w >= 0 ? 2.0 : -2.0;
  return e.vec() * s;
}

double attitude_error_angle(const Quat& q, const Quat& q_cmd) {
  const Quat e = conj(q) * q_cmd;
  return 2.0 * std::atan2(norm(e.vec()), std::fabs(e.w));
}

double mass_flow_pitch_damping(double mdot, double dit_dmp, double le, double re, bool idot, bool jet) {
  return (idot ? -mdot * dit_dmp : 0.0) + (jet ? mdot * (le * le + re * re / 4.0) : 0.0);
}

}  // namespace fts::d3
