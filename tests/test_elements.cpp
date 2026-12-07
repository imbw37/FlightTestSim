#include <doctest/doctest.h>

#include <cmath>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/vec3.hpp"

using namespace fts;

TEST_CASE("elements round trip") {
  const Elements in{7000e3, 0.1, 0.9, 0.3, 0.5, 1.0};
  const State6 s = elements_to_rv(in, c::GM_EARTH);
  const Elements out = rv_to_elements(s, c::GM_EARTH);
  CHECK(std::abs(out.a - in.a) < 1e-4);
  CHECK(std::abs(out.e - in.e) < 1e-10);
  CHECK(std::abs(out.i - in.i) < 1e-10);
  CHECK(std::abs(out.raan - in.raan) < 1e-10);
  CHECK(std::abs(out.argp - in.argp) < 1e-10);
  CHECK(std::abs(out.mean_anomaly - in.mean_anomaly) < 1e-10);
}

TEST_CASE("elements degenerate conventions") {
  const Elements circ{7000e3, 0.0, 0.5, 0.3, 0.0, 1.0};
  const Elements o = rv_to_elements(elements_to_rv(circ, c::GM_EARTH), c::GM_EARTH);
  CHECK(o.argp == 0.0);
  CHECK(std::abs(o.mean_anomaly - 1.0) < 1e-9);
  const Elements eq{7000e3, 0.1, 0.0, 0.0, 0.5, 1.0};
  const Elements q = rv_to_elements(elements_to_rv(eq, c::GM_EARTH), c::GM_EARTH);
  CHECK(q.raan == 0.0);
  CHECK(q.i == 0.0);
}
