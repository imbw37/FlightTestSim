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
#include <vector>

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
// The cost need not be monotonic just above the current apogee (dv1 also adds horizontal
// speed, which dv2 then saves), so the range is scanned in 1 km steps and the last crossing
// is bisected.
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
// not decrease with h_a: plain bisection). h_cap when the budget reaches beyond it. Plan
// Task 5's elliptical rule; fts_make_ranges keeps it as a diagnostic only (see
// max_apogee_by_fuel).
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

// ---- Finite first burn (timing, the cutoff perigee, the elliptical fuel use)
// The temporary guidance's first burn thrusts at the velocity's flight-path angle (in the
// orbit plane: along v) until the apogee reaches the target. A point-mass integration of that
// burn (central gravity, vacuum thrust along v, RK4) gives what the impulse cannot:
//   - the separation time of a circular target: ignition + burn + two-body coast to the
//     apogee + half the circularisation burn (the guidance re-ignites half a burn before
//     the apogee). Checked against 6DOF flights within 2 s (A 290-905 km, B 400-1,008 km);
//   - the perigee at the cutoff of an elliptical target (the guidance finishes there).
//     6DOF B 1,500 kg GTO: 257.5 km, this model 258 km;
//   - the propellant of an elliptical target (max_apogee_by_fuel); GTO within 0.4 %.
// The circular fuel rule stays the impulsive one above (dv1 + dv2): it agrees with the 6DOF
// within about 1 % of dv_avail.

inline double perigee_radius(const Vec3& r, const Vec3& v) {
  const double energy = 0.5 * dot(v, v) - kMu / norm(r);
  const Vec3 h = cross(r, v);
  const double hh = dot(h, h);
  const double e = std::sqrt(std::max(0.0, 1.0 + 2.0 * energy * hh / (kMu * kMu)));
  return hh / (kMu * (1.0 + e));
}

// Two-body time from the state to the next apogee [s]; 0 for a (nearly) circular orbit or
// at the apogee; +inf when unbound.
inline double time_to_apogee(const Vec3& r, const Vec3& v) {
  const double rn = norm(r);
  const double energy = 0.5 * dot(v, v) - kMu / rn;
  if (!(energy < 0)) return std::numeric_limits<double>::infinity();
  const double a = -kMu / (2 * energy);
  const Vec3 h = cross(r, v);
  const double e = std::sqrt(std::max(0.0, 1.0 - dot(h, h) / (kMu * a)));
  if (e < 1e-9) return 0.0;
  const double cos_e = std::clamp((1.0 - rn / a) / e, -1.0, 1.0);
  const double sin_e = dot(r, v) / (e * std::sqrt(kMu * a));
  const double ecc = std::atan2(sin_e, cos_e);
  double m = ecc - e * std::sin(ecc);
  if (m < 0) m += 2 * c::PI;
  const double n = std::sqrt(kMu / (a * a * a));
  return (m <= c::PI ? c::PI - m : 3 * c::PI - m) / n;
}

struct Engine {
  double thrust = 0;  // vacuum thrust [N]
  double ve = 0;      // effective exhaust speed Isp_vac g0 [m/s]
  double mdot() const { return thrust / ve; }
};

struct BurnSample {
  double t = 0;     // since ignition [s]
  double mass = 0;  // [kg]
  Vec3 r, v;
};

// The burn from (r, v, m0) until the apogee reaches r_cap, the orbit is unbound, or the mass
// reaches m_dry (the last step is shortened to end there). First sample: the ignition state.
inline std::vector<BurnSample> first_burn(const Vec3& r, const Vec3& v, double m0, double m_dry, const Engine& eng,
                                          double r_cap, double dt = 0.05) {
  std::vector<BurnSample> out{{0.0, m0, r, v}};
  const double mdot = eng.mdot();
  auto acc = [&](const Vec3& rr, const Vec3& vv, double m) {
    const double rn = norm(rr);
    return rr * (-kMu / (rn * rn * rn)) + normalized(vv) * (eng.thrust / m);
  };
  BurnSample s = out.front();
  while (s.mass > m_dry && apogee_radius(s.r, s.v) < r_cap) {
    const double h = std::min(dt, (s.mass - m_dry) / mdot);
    const double m_mid = s.mass - 0.5 * mdot * h, m_end = s.mass - mdot * h;
    const Vec3 k1r = s.v, k1v = acc(s.r, s.v, s.mass);
    const Vec3 k2r = s.v + k1v * (h / 2), k2v = acc(s.r + k1r * (h / 2), k2r, m_mid);
    const Vec3 k3r = s.v + k2v * (h / 2), k3v = acc(s.r + k2r * (h / 2), k3r, m_mid);
    const Vec3 k4r = s.v + k3v * h, k4v = acc(s.r + k3r * h, k4r, m_end);
    s.r += (k1r + k2r * 2 + k3r * 2 + k4r) * (h / 6);
    s.v += (k1v + k2v * 2 + k3v * 2 + k4v) * (h / 6);
    s.mass = h < dt ? m_dry : m_end;
    s.t += h;
    out.push_back(s);
  }
  return out;
}

// Predicted separation time [s since lift-off] of a circular target whose first burn ends
// at sample s (the apogee of s's orbit is the target): t_ignition + s.t + coast to the apogee
// + half the circularisation burn from the apogee speed to the circular speed there.
inline double predicted_separation(double t_ignition, const BurnSample& s, const Engine& eng) {
  const double ra = apogee_radius(s.r, s.v);
  const double dv2 = std::max(0.0, std::sqrt(kMu / ra) - norm(cross(s.r, s.v)) / ra);
  const double burn2 = s.mass * (1.0 - std::exp(-dv2 / eng.ve)) / eng.mdot();
  return t_ignition + s.t + time_to_apogee(s.r, s.v) + 0.5 * burn2;
}

namespace detail {
inline double apogee_altitude(const BurnSample& s) { return apogee_radius(s.r, s.v) - kEquatorialRadius; }
}  // namespace detail

// Largest apogee altitude [m] of the trace whose predicted circular separation is at most
// t_limit (linear between samples); NaN when even the first sample is too late.
inline double max_circular_altitude_by_time(const std::vector<BurnSample>& trace, double t_ignition,
                                            const Engine& eng, double t_limit) {
  double last = std::numeric_limits<double>::quiet_NaN();
  for (size_t i = 0; i < trace.size(); ++i) {
    const double t = predicted_separation(t_ignition, trace[i], eng);
    if (t <= t_limit) {
      last = detail::apogee_altitude(trace[i]);
      continue;
    }
    if (i == 0) return last;
    const double t0 = predicted_separation(t_ignition, trace[i - 1], eng);
    const double f = (t_limit - t0) / (t - t0);
    const double h0 = detail::apogee_altitude(trace[i - 1]), h1 = detail::apogee_altitude(trace[i]);
    return std::isfinite(h1) ? h0 + f * (h1 - h0) : h0;
  }
  return last;
}

// Elliptical fuel limit: the apogee altitude [m] of the trace where the burn has spent
// budget = ve ln(m0 / m) (linear between samples); the trace's last apogee when the budget
// is not spent by then (the trace reached its apogee cap). The guidance's elliptical target
// is exactly this burn, cut at the apogee, so its gravity loss counts: the impulsive dv1
// underestimated it (6DOF B 6,000 kg ran dry at 669 km for an impulsive limit of 848 km;
// B 2,000 kg at its impulsive limit kept 2.1 % instead of 5 %).
inline double max_apogee_by_fuel(const std::vector<BurnSample>& trace, double m0, const Engine& eng, double budget) {
  const double m_budget = m0 * std::exp(-budget / eng.ve);
  for (size_t i = 1; i < trace.size(); ++i) {
    if (trace[i].mass > m_budget) continue;
    const double f = (trace[i - 1].mass - m_budget) / (trace[i - 1].mass - trace[i].mass);
    const double h0 = detail::apogee_altitude(trace[i - 1]), h1 = detail::apogee_altitude(trace[i]);
    return std::isfinite(h1) ? h0 + f * (h1 - h0) : h0;
  }
  return detail::apogee_altitude(trace.back());
}

// Smallest apogee altitude [m] of the trace at which the perigee is at least r_p_min (linear
// between samples): an elliptical cutoff below it leaves a sub-orbital or too-low perigee.
// NaN when the burn never gets there.
inline double min_apogee_for_perigee(const std::vector<BurnSample>& trace, double r_p_min) {
  for (size_t i = 0; i < trace.size(); ++i) {
    const double rp = perigee_radius(trace[i].r, trace[i].v);
    if (rp < r_p_min) continue;
    if (i == 0) return detail::apogee_altitude(trace[0]);
    const double rp0 = perigee_radius(trace[i - 1].r, trace[i - 1].v);
    const double f = (r_p_min - rp0) / (rp - rp0);
    const double h0 = detail::apogee_altitude(trace[i - 1]), h1 = detail::apogee_altitude(trace[i]);
    return std::isfinite(h1) ? h0 + f * (h1 - h0) : h0;
  }
  return std::numeric_limits<double>::quiet_NaN();
}

}  // namespace fts::sim::range_math
