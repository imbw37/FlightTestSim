#include <doctest/doctest.h>

#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

#include "fts/constants.hpp"
#include "fts/gravity.hpp"
#include "fts/vec3.hpp"

using namespace fts;

namespace {
const GravityField& egm() {
  static const GravityField g =
      GravityField::load_gfc(std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc", 120);
  return g;
}
}  // namespace

TEST_CASE("EGM2008 reference accelerations") {
  const auto& g = egm();
  CHECK(g.max_degree() == 120);
  {
    Vec3 a = g.accel_ecef({-2.1e6, 5.3e6, 3.7e6}, 120);
    CHECK(std::abs(a.x - 2.66437016947825) < 1e-10);
    CHECK(std::abs(a.y - -6.7249213131241889) < 1e-10);
    CHECK(std::abs(a.z - -4.7082046065951131) < 1e-10);
  }
  {
    Vec3 a = g.accel_ecef({4.0e6, 3.5e6, 3.9e6}, 36);
    CHECK(std::abs(a.x - -5.558718693324928) < 1e-10);
    CHECK(std::abs(a.y - -4.8641073133973123) < 1e-10);
    CHECK(std::abs(a.z - -5.4361927661544938) < 1e-10);
  }
  {
    Vec3 a = g.accel_ecef({4126882.2, -5502509.6, 0}, 2);
    CHECK(std::abs(a.x - -5.0623198744544675) < 1e-12);
    CHECK(std::abs(a.y - 6.7498876873006717) < 1e-12);
    CHECK(std::abs(a.z - -3.4555905099876634e-08) < 1e-12);
  }
}

TEST_CASE("J2 only matches analytic") {
  std::istringstream in(
      "gfc 0 0 1.0d0 0.0d0 0.0d0 0.0d0\n"
      "gfc 2 0 -0.484165143790815e-03 0.0 0.0 0.0\n");
  GravityField g = GravityField::parse_gfc(in, 2);
  Vec3 r{4126882.2, -5502509.6, 1.2e6};
  double rn = norm(r), r2 = rn * rn;
  double J2 = 0.484165143790815e-3 * std::sqrt(5.0);
  double k = -1.5 * J2 * c::GM_EARTH * c::R_EGM * c::R_EGM / std::pow(rn, 5);
  double zz = r.z * r.z / r2;
  Vec3 ref = -c::GM_EARTH / (rn * rn * rn) * r +
             Vec3{k * r.x * (1 - 5 * zz), k * r.y * (1 - 5 * zz), k * r.z * (3 - 5 * zz)};
  Vec3 a = g.accel_ecef(r, 2);
  CHECK(norm(a - ref) / norm(ref) < 1e-14);
}

namespace {
Vec3 fd_gradient(const GravityField& g, Vec3 r, int n, double h) {
  auto d = [&](Vec3 e) { return (g.potential(r + e * h, n) - g.potential(r - e * h, n)) / (2 * h); };
  return {d({1, 0, 0}), d({0, 1, 0}), d({0, 0, 1})};
}
}  // namespace

TEST_CASE("gradient of potential") {
  Vec3 r{-2.1e6, 5.3e6, 3.7e6};
  Vec3 a = egm().accel_ecef(r, 120);
  Vec3 f = fd_gradient(egm(), r, 120, 0.5);
  CHECK(norm(a - f) < 1e-7);
}

TEST_CASE("pole point is finite and matches finite difference") {
  Vec3 r{0, 0, 7.0e6};
  Vec3 a = egm().accel_ecef(r, 120);
  CHECK(std::isfinite(a.x));
  CHECK(std::isfinite(a.y));
  CHECK(std::isfinite(a.z));
  Vec3 f = fd_gradient(egm(), r, 120, 0.5);
  CHECK(norm(a - f) < 1e-7);
}

TEST_CASE("degree out of range throws") {
  CHECK_THROWS_AS(egm().accel_ecef({7e6, 0, 0}, 1), std::invalid_argument);
  CHECK_THROWS_AS(egm().accel_ecef({7e6, 0, 0}, 121), std::invalid_argument);
  CHECK_THROWS_AS(GravityField::load_gfc(std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc", 121),
                  std::invalid_argument);
  CHECK_THROWS_AS(GravityField::load_gfc("/nonexistent/x.gfc", 36), std::runtime_error);
}

TEST_CASE("high sectoral terms are not dropped") {
  std::istringstream in(
      "gfc 0 0 1.0d0 0.0d0 0.0d0 0.0d0\n"
      "gfc 120 120 1.0d-6 0.0 0.0 0.0\n");
  GravityField g = GravityField::parse_gfc(in, 120);
  Vec3 r{7.0e6, 0, 0};
  Vec3 a = g.accel_ecef(r, 120);
  double rn = norm(r);
  Vec3 central = -c::GM_EARTH / (rn * rn * rn) * r;
  CHECK(std::isfinite(a.x));
  CHECK(std::isfinite(a.y));
  CHECK(std::isfinite(a.z));
  CHECK(norm(a - central) > 1e-9);
}

TEST_CASE("shipped coefficient file is complete") {
  // n = 0 (1 line) + n = 2..120 (sum of n+1 = 7,378 lines) = 7,379 gfc lines.
  CHECK(egm().parsed_lines() == 7379);
  CHECK(egm().max_degree() == 120);
}
