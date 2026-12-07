#include "fts/elements.hpp"

#include <cmath>

#include "fts/constants.hpp"

namespace fts {

namespace {

constexpr double kTwoPi = 2.0 * c::PI;

double wrap_2pi(double x) {
  x = std::fmod(x, kTwoPi);
  if (x < 0) x += kTwoPi;
  if (x >= kTwoPi) x = 0.0;
  return x;
}

double solve_kepler(double M, double e) {
  double E = e < 0.8 ? M : c::PI;
  for (int k = 0; k < 100; ++k) {
    const double dE = (E - e * std::sin(E) - M) / (1.0 - e * std::cos(E));
    E -= dE;
    if (std::abs(dE) < 1e-15) break;
  }
  return E;
}

}  // namespace

Elements rv_to_elements(const State6& s, double gm) {
  const Vec3 r = s.r, v = s.v;
  const double rn = norm(r);
  const Vec3 h = cross(r, v);
  const double hn = norm(h);
  const Vec3 evec = cross(v, h) / gm - r / rn;
  const double e = norm(evec);
  const double a = 1.0 / (2.0 / rn - dot(v, v) / gm);
  const double inc = std::acos(std::fmax(-1.0, std::fmin(1.0, h.z / hn)));

  Vec3 node{-h.y, h.x, 0.0};  // k x h
  const double nn = norm(node);
  const bool equatorial = inc < 1e-12;
  const bool circular = e < 1e-12;

  double raan = 0.0;
  Vec3 xaxis{1, 0, 0};  // reference direction for in-plane angles
  if (!equatorial) {
    raan = wrap_2pi(std::atan2(node.y, node.x));
    xaxis = node / nn;
  }
  const Vec3 yaxis = cross(h / hn, xaxis);  // completes the in-plane frame

  double argp = 0.0, nu;
  if (circular) {
    nu = std::atan2(dot(r, yaxis), dot(r, xaxis));  // argument of latitude
  } else {
    argp = wrap_2pi(std::atan2(dot(evec, yaxis), dot(evec, xaxis)));
    const Vec3 ex = evec / e;
    const Vec3 ey = cross(h / hn, ex);
    nu = std::atan2(dot(r, ey), dot(r, ex));
  }
  const double E = 2.0 * std::atan2(std::sqrt(1 - e) * std::sin(nu / 2), std::sqrt(1 + e) * std::cos(nu / 2));
  const double M = wrap_2pi(E - e * std::sin(E));
  return {a, e, inc, raan, argp, M};
}

State6 elements_to_rv(const Elements& el, double gm) {
  const double e = el.e;
  const double E = solve_kepler(wrap_2pi(el.mean_anomaly), e);
  const double nu = 2.0 * std::atan2(std::sqrt(1 + e) * std::sin(E / 2), std::sqrt(1 - e) * std::cos(E / 2));
  const double p = el.a * (1 - e * e);
  const double r = p / (1 + e * std::cos(nu));
  const double xp = r * std::cos(nu), yp = r * std::sin(nu);
  const double sq = std::sqrt(gm / p);
  const double vx = -sq * std::sin(nu), vy = sq * (e + std::cos(nu));
  const double ci = std::cos(el.i), si = std::sin(el.i);
  const double cO = std::cos(el.raan), sO = std::sin(el.raan);
  const double cw = std::cos(el.argp), sw = std::sin(el.argp);
  const Vec3 P{cO * cw - sO * sw * ci, sO * cw + cO * sw * ci, sw * si};
  const Vec3 Q{-cO * sw - sO * cw * ci, -sO * sw + cO * cw * ci, cw * si};
  return {xp * P + yp * Q, vx * P + vy * Q};
}

}  // namespace fts
