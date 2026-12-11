#pragma once
// Impulsive two-body model of the target range table (design 6.1, plan Task 5), used by
// fts_make_ranges on the state at last-stage ignition (r, v). Radii in metres from the
// Earth's centre; target altitudes from the equatorial radius, r_t = 6,378,137 m + h.
//   dv1(r_t): instantaneous speed change along v (flight-path angle kept) that puts the
//             two-body apogee at r_t; bisection on the speed.
//   dv2(r_t): at that apogee, from the apogee speed to the circular speed sqrt(mu / r_t).
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include "fts/constants.hpp"
#include "fts/vec3.hpp"

namespace fts::sim::range_math {

inline constexpr double kMu = c::GM_EARTH;
inline constexpr double kEquatorialRadius = 6378137.0;  // m (Global Constraints)
inline constexpr double kScanStep = 1e3;                // m, circular search scan

// Two-body apogee radius [m]; +inf when the orbit is unbound.
inline double apogee_radius(const Vec3& r, const Vec3& v) {
  const double rn = norm(r);
  const double energy = 0.5 * dot(v, v) - kMu / rn;
  if (!(energy < 0)) return std::numeric_limits<double>::infinity();
  const double a = -kMu / (2 * energy);
  const Vec3 h = cross(r, v);
  const double e = std::sqrt(std::max(0.0, 1.0 - dot(h, h) / (kMu * a)));
  return a * (1 + e);
}

// dv1 [m/s]; 0 when the apogee is already at or above r_t. The apogee radius does not
// decrease with the speed at a fixed direction, and is unbound at the escape speed.
inline double dv_raise_apogee(const Vec3& r, const Vec3& v, double r_t) {
  const double s0 = norm(v);
  if (apogee_radius(r, v) >= r_t) return 0.0;
  const Vec3 u = v / s0;
  double lo = s0, hi = std::sqrt(2 * kMu / norm(r));
  for (int i = 0; i < 200 && hi - lo > 1e-9 * hi; ++i) {
    const double mid = 0.5 * (lo + hi);
    (apogee_radius(r, u * mid) >= r_t ? hi : lo) = mid;
  }
  return 0.5 * (lo + hi) - s0;
}

// dv2 [m/s] after dv1 to the apogee r_t (r_t not below the current apogee).
inline double dv_circularize(const Vec3& r, const Vec3& v, double r_t) {
  const Vec3 v1 = normalized(v) * (norm(v) + dv_raise_apogee(r, v, r_t));
  return std::sqrt(kMu / r_t) - norm(cross(r, v1)) / r_t;
}

namespace detail {
// Largest x in [x0, x_cap] with ok(x): the last x0 + k * step that is ok, refined by
// bisection against the next scan point. x_cap when ok(x_cap); NaN when no scan point is ok.
inline double last_ok(const std::function<bool(double)>& ok, double x0, double x_cap, double step) {
  if (ok(x_cap)) return x_cap;
  double last = std::numeric_limits<double>::quiet_NaN();
  for (double x = x0; x < x_cap; x += step)
    if (ok(x)) last = x;
  if (std::isnan(last)) return last;
  double lo = last, hi = std::min(last + step, x_cap);
  for (int i = 0; i < 200 && hi - lo > 1e-3; ++i) {
    const double mid = 0.5 * (lo + hi);
    (ok(mid) ? lo : hi) = mid;
  }
  return lo;
}
}  // namespace detail

// Largest circular altitude h [m] in [apogee altitude, h_cap] with dv1 + dv2 <= budget.
// The cost first falls with h (a higher apogee is reached with more horizontal speed) and
// then rises, so the range is scanned in 1 km steps and the last crossing is bisected.
// NaN when no circular orbit is affordable; h_cap when the budget reaches beyond it.
inline double max_circular_altitude(const Vec3& r, const Vec3& v, double budget, double h_cap) {
  const auto ok = [&](double h) {
    const double r_t = kEquatorialRadius + h;
    return dv_raise_apogee(r, v, r_t) + dv_circularize(r, v, r_t) <= budget;
  };
  return detail::last_ok(ok, apogee_radius(r, v) - kEquatorialRadius, h_cap, kScanStep);
}

// Smallest circular altitude [m] above the current apogee with dv1 + dv2 <= budget
// (diagnostic: where the cost's falling branch crosses the budget); NaN when none.
inline double min_circular_altitude(const Vec3& r, const Vec3& v, double budget, double h_cap) {
  const auto cost_ok = [&](double h) {
    const double r_t = kEquatorialRadius + h;
    return dv_raise_apogee(r, v, r_t) + dv_circularize(r, v, r_t) <= budget;
  };
  const double h0 = apogee_radius(r, v) - kEquatorialRadius;
  for (double h = h0; h < h_cap; h += kScanStep) {
    if (!cost_ok(h)) continue;
    if (h == h0) return h0;
    double lo = h - kScanStep, hi = h;
    for (int i = 0; i < 200 && hi - lo > 1e-3; ++i) {
      const double mid = 0.5 * (lo + hi);
      (cost_ok(mid) ? hi : lo) = mid;
    }
    return hi;
  }
  return std::numeric_limits<double>::quiet_NaN();
}

// Largest apogee altitude h_a [m] in [apogee altitude, h_cap] with dv1 <= budget (dv1 does
// not decrease with h_a: plain bisection). h_cap when the budget reaches beyond it.
inline double max_apogee_altitude(const Vec3& r, const Vec3& v, double budget, double h_cap) {
  const auto ok = [&](double h) { return dv_raise_apogee(r, v, kEquatorialRadius + h) <= budget; };
  if (ok(h_cap)) return h_cap;
  double lo = apogee_radius(r, v) - kEquatorialRadius, hi = h_cap;
  for (int i = 0; i < 200 && hi - lo > 1e-3; ++i) {
    const double mid = 0.5 * (lo + hi);
    (ok(mid) ? lo : hi) = mid;
  }
  return lo;
}

}  // namespace fts::sim::range_math
