#pragma once
#include <functional>

namespace fts {

using Deriv = std::function<void(double t, const double* y, double* dy)>;
using StepCallback = std::function<bool(double t, const double* y)>;  // false stops

struct Dop853Stats {
  long accepted = 0, rejected = 0, evaluations = 0;
  bool stopped = false;
};

// Integrates the 6-component state y in place from t0 to t1 (DOP853, SciPy
// step control; error scale rtol*|r| for position, rtol*|v| for velocity).
// h: initial step on entry, last proposed step on exit (the final clamped
// step does not overwrite it). stats accumulates across calls. Returns the
// time reached (less than t1 only if cb returned false).
double dop853_integrate(const Deriv& f, double t0, double* y, double t1, double rtol, double& h,
                        const StepCallback& cb, Dop853Stats& stats);

}  // namespace fts
