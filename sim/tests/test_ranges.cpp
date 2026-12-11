#include <doctest/doctest.h>

#include <cmath>

#include "fts/constants.hpp"
#include "range_math.hpp"

using namespace fts;
using namespace fts::sim;

namespace {
constexpr double kMu = c::GM_EARTH;
constexpr double kReq = 6378137.0;
}  // namespace

TEST_CASE("range model matches the Hohmann transfer") {
  // Circular orbit at 300 km, horizontal velocity: dv1 + dv2 is the Hohmann transfer.
  const double r1 = kReq + 300e3, r2 = kReq + 800e3;
  const Vec3 r{r1, 0, 0}, v{0, std::sqrt(kMu / r1), 0};
  const double h1 = std::sqrt(kMu / r1) * (std::sqrt(2 * r2 / (r1 + r2)) - 1);
  const double h2 = std::sqrt(kMu / r2) * (1 - std::sqrt(2 * r1 / (r1 + r2)));
  CHECK(range_math::dv_raise_apogee(r, v, r2) == doctest::Approx(h1).epsilon(1e-9));
  CHECK(range_math::dv_circularize(r, v, r2) == doctest::Approx(h2).epsilon(1e-9));
  CHECK(range_math::apogee_radius(r, v) == doctest::Approx(r1));
  // apogee already at or above the target: no first impulse
  CHECK(range_math::dv_raise_apogee(r, v, r1 - 1e3) == 0.0);

  // the largest targets for a budget equal to the transfer cost are the transfer's targets
  CHECK(range_math::max_circular_altitude(r, v, h1 + h2, 50000e3) / 1e3 == doctest::Approx(800.0).epsilon(1e-6));
  CHECK(range_math::max_apogee_altitude(r, v, h1, 100000e3) / 1e3 == doctest::Approx(800.0).epsilon(1e-6));
  // capped when the budget reaches beyond the cap; NaN when no circular orbit is affordable
  CHECK(range_math::max_apogee_altitude(r, v, 5000, 100000e3) == 100000e3);
  CHECK(std::isnan(range_math::max_circular_altitude(r, v * 0.5, 100, 50000e3)));
}

TEST_CASE("range model keeps the flight-path angle") {
  // Climbing sub-orbital state (A-like last-stage ignition): 93 km, 3 km/s, 33 deg.
  const double r0 = kReq + 93e3, g = 33 * c::DEG, s = 3000;
  const Vec3 r{r0, 0, 0}, v{s * std::sin(g), s * std::cos(g), 0};
  const double r_t = kReq + 500e3;
  const double dv1 = range_math::dv_raise_apogee(r, v, r_t);
  CHECK(dv1 > 0);
  const Vec3 v1 = normalized(v) * (s + dv1);
  CHECK(range_math::apogee_radius(r, v1) == doctest::Approx(r_t).epsilon(1e-9));
  // dv2: from the apogee speed (angular momentum / r_t) to the circular speed
  CHECK(range_math::dv_circularize(r, v, r_t) ==
        doctest::Approx(std::sqrt(kMu / r_t) - norm(cross(r, v1)) / r_t).epsilon(1e-9));
  // the largest circular altitude spends exactly the budget
  const double budget = 5600;  // cost 5,354 m/s at 300 km, 5,540 m/s at 500 km
  const double h = range_math::max_circular_altitude(r, v, budget, 50000e3);
  REQUIRE(std::isfinite(h));
  CHECK(range_math::dv_raise_apogee(r, v, kReq + h) + range_math::dv_circularize(r, v, kReq + h) ==
        doctest::Approx(budget).epsilon(1e-6));
  CHECK(range_math::dv_raise_apogee(r, v, kReq + h + 1e3) + range_math::dv_circularize(r, v, kReq + h + 1e3) >
        budget);
}
