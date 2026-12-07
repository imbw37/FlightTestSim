#pragma once
#include "fts/vec3.hpp"

namespace fts {

// Classical elements of an elliptic orbit (e < 1). Angles in radians;
// raan/argp/mean_anomaly in [0, 2*pi), i in [0, pi].
// Degenerate conventions: e < 1e-12 -> argp = 0 and the anomaly is measured
// from the ascending node; i < 1e-12 -> raan = 0.
struct Elements {
  double a, e, i, raan, argp, mean_anomaly;
};

Elements rv_to_elements(const State6& s, double gm);
State6 elements_to_rv(const Elements& el, double gm);

}  // namespace fts
