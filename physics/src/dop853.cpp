#include "fts/dop853.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "dop853_coefficients.hpp"

namespace fts {

namespace {
constexpr int N = 6;
constexpr double kSafety = 0.9, kMinFactor = 0.2, kMaxFactor = 10.0, kExp = -1.0 / 8.0;

double norm3(const double* a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
}  // namespace

double dop853_integrate(const Deriv& f, double t, double* y, double t1, double rtol, double& h,
                        const StepCallback& cb, Dop853Stats& stats) {
  using namespace detail;
  if (!(h > 0.0) || !std::isfinite(h)) throw std::runtime_error("dop853: step size must be positive and finite");
  if (!std::isfinite(t) || !std::isfinite(t1) || t1 < t)
    throw std::runtime_error("dop853: invalid integration interval");
  std::array<std::array<double, N>, 13> K{};
  std::array<double, N> yn{}, fy{}, tmp{};

  f(t, y, fy.data());
  ++stats.evaluations;
  for (int i = 0; i < N; ++i)
    if (!std::isfinite(fy[i])) throw std::runtime_error("dop853: non-finite derivative");
  while (t < t1) {
    // The carried h is kept; only the step actually taken is clamped.
    double hs = h;
    bool clamped = t + hs > t1;
    if (clamped) hs = t1 - t;
    bool rejected = false;
    for (;;) {
      K[0] = fy;
      for (int s = 1; s < DOP_STAGES; ++s) {
        for (int i = 0; i < N; ++i) {
          double a = 0;
          for (int j = 0; j < s; ++j) a += DA[s][j] * K[j][i];
          tmp[i] = y[i] + hs * a;
        }
        f(t + DC[s] * hs, tmp.data(), K[s].data());
      }
      for (int i = 0; i < N; ++i) {
        double a = 0;
        for (int j = 0; j < DOP_STAGES; ++j) a += DB[j] * K[j][i];
        yn[i] = y[i] + hs * a;
      }
      f(t + hs, yn.data(), K[12].data());
      stats.evaluations += DOP_STAGES;  // stages 1..11 plus the FSAL evaluation

      const double rn = std::max(norm3(y), norm3(yn.data()));
      const double vn = std::max(norm3(y + 3), norm3(yn.data() + 3));
      double e5 = 0, e3 = 0;
      for (int i = 0; i < N; ++i) {
        const double sc = rtol * (i < 3 ? rn : vn);
        double a = 0, b = 0;
        for (int j = 0; j < 13; ++j) {
          a += DE5[j] * K[j][i];
          b += DE3[j] * K[j][i];
        }
        a /= sc;
        b /= sc;
        e5 += a * a;
        e3 += b * b;
      }
      const double err = (e5 == 0 && e3 == 0) ? 0.0 : std::fabs(hs) * e5 / std::sqrt((e5 + 0.01 * e3) * 6);

      if (!std::isfinite(err)) throw std::runtime_error("dop853: non-finite error norm");

      if (err < 1) {
        double fac = err == 0 ? kMaxFactor : std::min(kMaxFactor, kSafety * std::pow(err, kExp));
        if (rejected) fac = std::min(1.0, fac);
        t = clamped ? t1 : t + hs;
        std::copy(yn.begin(), yn.end(), y);
        fy = K[12];
        for (int i = 0; i < N; ++i)
          if (!std::isfinite(fy[i])) throw std::runtime_error("dop853: non-finite derivative");
        // Keep the controller's next step; a clamped final step must not shrink it.
        h = clamped ? std::max(h, hs * fac) : hs * fac;
        ++stats.accepted;
        if (cb && !cb(t, y)) {
          stats.stopped = true;
          return t;
        }
        break;
      }
      hs *= std::max(kMinFactor, kSafety * std::pow(err, kExp));
      h = hs;
      if (!(hs > 0) || hs < 1e-12 * std::max(1.0, std::fabs(t)))
        throw std::runtime_error("dop853: step size underflow");
      clamped = false;
      rejected = true;
      ++stats.rejected;
    }
  }
  return t;
}

}  // namespace fts
