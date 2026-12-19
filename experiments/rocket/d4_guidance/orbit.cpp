#include "orbit.hpp"

#include <algorithm>
#include <cmath>

namespace fts::d4 {

TwoBody two_body(const Vec3& r, const Vec3& v, double mu) {
  TwoBody o;
  const double rn = norm(r), v2 = dot(v, v);
  o.energy = 0.5 * v2 - mu / rn;
  o.a = 1.0 / (2.0 / rn - v2 / mu);
  const Vec3 ev = ((v2 - mu / rn) * r - dot(r, v) * v) / mu;
  o.e = norm(ev);
  o.h = cross(r, v);
  const double hn = norm(o.h);
  double c = o.h.z / hn;
  if (c > 1.0) c = 1.0;
  if (c < -1.0) c = -1.0;
  o.i = std::acos(c);
  o.r_apo = o.a * (1.0 + o.e);
  o.r_peri = o.a * (1.0 - o.e);
  return o;
}

void elements_to_state(const Classical& el, double mu, Vec3* r, Vec3* v) {
  const double p = el.a * (1.0 - el.e * el.e);
  const double cn = std::cos(el.nu), sn = std::sin(el.nu);
  const double rr = p / (1.0 + el.e * cn);
  const Vec3 rp{rr * cn, rr * sn, 0.0};
  const double k = std::sqrt(mu / p);
  const Vec3 vp{-k * sn, k * (el.e + cn), 0.0};
  const double cO = std::cos(el.raan), sO = std::sin(el.raan);
  const double ci = std::cos(el.i), si = std::sin(el.i);
  const double cw = std::cos(el.argp), sw = std::sin(el.argp);
  // columns of R3(-raan) R1(-i) R3(-argp)
  const Vec3 P{cO * cw - sO * sw * ci, sO * cw + cO * sw * ci, sw * si};
  const Vec3 Q{-cO * sw - sO * cw * ci, -sO * sw + cO * cw * ci, cw * si};
  *r = rp.x * P + rp.y * Q;
  *v = vp.x * P + vp.y * Q;
}

namespace {
// Stumpff functions C(z), S(z).
void stumpff(double z, double* C, double* S) {
  if (std::fabs(z) < 0.1) {
    // series: C = sum (-z)^k / (2k+2)!, S = sum (-z)^k / (2k+3)!
    double c = 0, s = 0, term_c = 0.5, term_s = 1.0 / 6.0;
    for (int k = 0; k < 12; ++k) {
      c += term_c;
      s += term_s;
      term_c *= -z / ((2.0 * k + 3.0) * (2.0 * k + 4.0));
      term_s *= -z / ((2.0 * k + 4.0) * (2.0 * k + 5.0));
    }
    *C = c;
    *S = s;
  } else if (z > 0) {
    const double sz = std::sqrt(z);
    *C = (1.0 - std::cos(sz)) / z;
    *S = (sz - std::sin(sz)) / (z * sz);
  } else {
    const double sz = std::sqrt(-z);
    *C = (std::cosh(sz) - 1.0) / (-z);
    *S = (std::sinh(sz) - sz) / (-z * sz);
  }
}
}  // namespace

bool kepler_propagate(const Vec3& r0v, const Vec3& v0v, double dt, double mu, Vec3* r, Vec3* v) {
  const double r0 = norm(r0v), sm = std::sqrt(mu);
  const double vr0 = dot(r0v, v0v) / r0;
  const double alpha = 2.0 / r0 - dot(v0v, v0v) / mu;
  if (dt == 0.0) {
    *r = r0v;
    *v = v0v;
    return true;
  }
  double chi = sm * std::fabs(alpha) * dt;
  if (!(alpha > 1e-12)) chi = sm * dt / r0;  // parabolic / hyperbolic start
  bool ok = false;
  for (int it = 0; it < 100; ++it) {
    const double z = alpha * chi * chi;
    double C, S;
    stumpff(z, &C, &S);
    const double F = r0 * vr0 / sm * chi * chi * C + (1.0 - alpha * r0) * chi * chi * chi * S + r0 * chi - sm * dt;
    const double dF = r0 * vr0 / sm * chi * (1.0 - z * S) + (1.0 - alpha * r0) * chi * chi * C + r0;
    const double d = F / dF;
    chi -= d;
    if (std::fabs(d) <= 1e-13 * std::max(1.0, std::fabs(chi))) {
      ok = true;
      break;
    }
  }
  const double z = alpha * chi * chi;
  double C, S;
  stumpff(z, &C, &S);
  const double f = 1.0 - chi * chi / r0 * C;
  const double g = dt - chi * chi * chi * S / sm;
  *r = f * r0v + g * v0v;
  const double rn = norm(*r);
  const double fd = sm / (rn * r0) * (z * chi * S - chi);
  const double gd = 1.0 - chi * chi / rn * C;
  *v = fd * r0v + gd * v0v;
  return ok;
}

}  // namespace fts::d4
