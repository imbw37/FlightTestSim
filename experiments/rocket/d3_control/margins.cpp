#include "margins.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <numbers>

namespace fts::d3 {

namespace {
using C = std::complex<double>;

C peval(const std::vector<double>& p, C s) {
  C v = 0.0;
  for (std::size_t i = p.size(); i-- > 0;) v = v * s + p[i];
  return v;
}

std::vector<double> pmul(const std::vector<double>& a, const std::vector<double>& b) {
  std::vector<double> r(a.size() + b.size() - 1, 0.0);
  for (std::size_t i = 0; i < a.size(); ++i)
    for (std::size_t j = 0; j < b.size(); ++j) r[i + j] += a[i] * b[j];
  return r;
}

std::vector<double> padd(const std::vector<double>& a, const std::vector<double>& b) {
  std::vector<double> r(std::max(a.size(), b.size()), 0.0);
  for (std::size_t i = 0; i < a.size(); ++i) r[i] += a[i];
  for (std::size_t i = 0; i < b.size(); ++i) r[i] += b[i];
  return r;
}
}  // namespace

bool hurwitz_stable(const std::vector<double>& poly) {
  std::vector<double> p = poly;
  while (!p.empty() && p.back() == 0.0) p.pop_back();
  if (p.size() < 2) return false;
  const int n = static_cast<int>(p.size()) - 1;  // degree
  // descending coefficients a0 s^n + a1 s^(n-1) + ...
  std::vector<double> a(p.rbegin(), p.rend());
  if (a[0] < 0)
    for (double& x : a) x = -x;
  for (double x : a)
    if (!(x > 0)) return false;  // necessary condition (also catches NaN)
  std::vector<double> r0, r1;
  for (int i = 0; i <= n; i += 2) r0.push_back(a[i]);
  for (int i = 1; i <= n; i += 2) r1.push_back(a[i]);
  for (int row = 0; row < n; ++row) {
    if (r1.empty()) return false;
    if (!(r1[0] > 0)) return false;  // sign change or zero in the first column
    std::vector<double> r2;
    for (std::size_t j = 0; j + 1 < r0.size(); ++j) {
      const double next = (j + 1 < r1.size()) ? r1[j + 1] : 0.0;
      r2.push_back((r1[0] * r0[j + 1] - r0[0] * next) / r1[0]);
    }
    r0 = r1;
    r1 = r2;
  }
  return true;
}

LoopMargins loop_margins(const std::vector<double>& num_in, const std::vector<double>& den_in, double T,
                         const SweepOptions& o) {
  LoopMargins m;
  // cancel common factors s (PD controller: no integral, N(0) = D(0) = 0)
  std::vector<double> num = num_in, den = den_in;
  while (num.size() > 1 && den.size() > 1 && num[0] == 0.0 && den[0] == 0.0) {
    num.erase(num.begin());
    den.erase(den.begin());
  }
  // type-0 loop (no free integrator after the cancellation): L(0) = N(0)/D(0) is real. If it is
  // negative, the Nyquist plot starts on the negative real axis: that is a crossing at w -> 0.
  bool start_on_axis = false;
  double lzero = 0;
  if (num[0] != 0.0 && den[0] != 0.0) {
    lzero = num[0] / den[0];
    start_on_axis = lzero < 0;
  }
  {
    const std::vector<double> num_d = T > 0 ? pmul(num, {1.0, -0.5 * T}) : num;
    const std::vector<double> den_d = T > 0 ? pmul(den, {1.0, 0.5 * T}) : den;
    m.stable = hurwitz_stable(padd(den_d, num_d));
  }
  auto L = [&](double w) {
    const C s(0.0, w);
    return peval(num, s) / peval(den, s) * std::exp(C(0.0, -w * T));
  };
  const double l0 = std::log10(o.w_lo), l1 = std::log10(o.w_hi);
  const int n = static_cast<int>(std::ceil((l1 - l0) * o.per_decade));
  auto wat = [&](int i) { return std::pow(10.0, l0 + (l1 - l0) * i / n); };
  auto refine = [&](double wa, double wb, auto f) {  // f(wa), f(wb) of opposite sign
    double fa = f(wa);
    for (int it = 0; it < 80; ++it) {
      const double wm = std::sqrt(wa * wb);
      const double fm = f(wm);
      if ((fm < 0) == (fa < 0)) wa = wm, fa = fm;
      else wb = wm;
    }
    return std::sqrt(wa * wb);
  };
  auto logmag = [&](double w) { return std::log(std::abs(L(w))); };
  auto imag = [&](double w) { return L(w).imag(); };
  if (start_on_axis) {
    ++m.phase_crossovers;
    const double mag = std::fabs(lzero);
    if (mag > 1) m.gain_reduction_db = 20.0 * std::log10(mag), m.w_gain_reduction = 0.0;
    else if (mag < 1) m.gain_increase_db = -20.0 * std::log10(mag), m.w_gain_increase = 0.0;
  }
  double w_prev = wat(0);
  C l_prev = L(w_prev);
  for (int i = 1; i <= n; ++i) {
    const double w = wat(i);
    const C l = L(w);
    const double g0 = std::log(std::abs(l_prev)), g1 = std::log(std::abs(l));
    if ((g0 < 0) != (g1 < 0)) {  // gain crossover
      const double wc = refine(w_prev, w, logmag);
      const double pm = 180.0 - std::fabs(std::arg(L(wc))) * 180.0 / std::numbers::pi;
      ++m.gain_crossovers;
      if (pm < m.phase_deg) m.phase_deg = pm, m.w_phase = wc;
    }
    if ((l_prev.imag() < 0) != (l.imag() < 0)) {  // crossing of the real axis
      const double wp = refine(w_prev, w, imag);
      const C lp = L(wp);
      if (lp.real() < 0) {
        ++m.phase_crossovers;
        const double mag = std::abs(lp);
        if (mag > 1) {
          const double db = 20.0 * std::log10(mag);
          if (db < m.gain_reduction_db) m.gain_reduction_db = db, m.w_gain_reduction = wp;
        } else {
          const double db = -20.0 * std::log10(mag);
          if (db < m.gain_increase_db) m.gain_increase_db = db, m.w_gain_increase = wp;
        }
      }
    }
    w_prev = w;
    l_prev = l;
  }
  return m;
}

LoopMargins pitch_loop_margins(const PlantCoefficients& p, double tau, const PitchGains& g, double delay,
                               const SweepOptions& o) {
  const std::vector<double> num = {p.m_delta * g.ki, p.m_delta * g.kp, p.m_delta * g.kd};
  const std::vector<double> den = pmul(pmul({0.0, 1.0}, {1.0, tau}), {-p.m_alpha, p.c_damp, p.it});
  return loop_margins(num, den, delay, o);
}

double pitch_loop_phase_deg(const PlantCoefficients& p, double tau, const PitchGains& g, double delay, double w) {
  const std::vector<double> num = {p.m_delta * g.ki, p.m_delta * g.kp, p.m_delta * g.kd};
  const std::vector<double> den = pmul(pmul({0.0, 1.0}, {1.0, tau}), {-p.m_alpha, p.c_damp, p.it});
  const C s(0.0, w);
  return std::arg(peval(num, s) / peval(den, s) * std::exp(C(0.0, -w * delay))) * 180.0 / std::numbers::pi;
}

}  // namespace fts::d3
