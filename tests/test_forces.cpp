#include <doctest/doctest.h>

#include <cmath>
#include <string>

#include "fts/atmosphere.hpp"
#include "fts/constants.hpp"
#include "fts/ephemeris.hpp"
#include "fts/forces.hpp"
#include "fts/gravity.hpp"
#include "fts/time_frames.hpp"

using namespace fts;

namespace {
const GravityField& egm() {
  static const GravityField g =
      GravityField::load_gfc(std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc", 120);
  return g;
}
}  // namespace

TEST_CASE("third body tidal") {
  Vec3 r{6778137.0, 0, 0};
  double d = 3.844e8;
  Vec3 a = third_body_accel(r, {d, 0, 0}, c::GM_MOON);
  double expected = c::GM_MOON * (1.0 / ((d - r.x) * (d - r.x)) - 1.0 / (d * d));
  CHECK(std::abs(a.x - expected) <= 1e-12 * std::abs(expected));
  CHECK(std::abs(a.x - 1.17e-6) < 0.03 * 1.17e-6);  // exact value 1.206e-6 (2.7% above linear estimate)
}

TEST_CASE("shadow factor limits") {
  Vec3 sun{c::AU, 0, 0};
  CHECK(shadow_factor({-7e6, 0, 0}, sun) == 0.0);
  CHECK(shadow_factor({7e6, 0, 0}, sun) == 1.0);
  CHECK(shadow_factor({1e6, 0, 0}, sun) == 0.0);  // inside the Earth
}

TEST_CASE("shadow factor is continuous through penumbra") {
  Vec3 sun{c::AU, 0, 0};
  double prev = shadow_factor({-7e6, 6.2e6, 0}, sun);
  bool partial = false;
  for (int i = 1; i <= 800000; ++i) {
    double nu = shadow_factor({-7e6, 6.2e6 + i, 0}, sun);
    CHECK(nu >= prev);
    CHECK(nu - prev < 1e-3);
    if (nu > 0.0 && nu < 1.0) partial = true;
    prev = nu;
  }
  CHECK(partial);
}

TEST_CASE("srp magnitude") {
  Vec3 sun{c::AU, 0, 0};
  Vec3 a = srp_accel({7e6, 0, 0}, sun, 0.013);
  double s = c::AU / (c::AU - 7e6);
  double expected = c::P_SUN * 0.013 * s * s;
  CHECK(std::abs(norm(a) - expected) <= 1e-12 * expected);
  CHECK(a.x < 0);
  CHECK(a.y == 0.0);
  CHECK(a.z == 0.0);
}

TEST_CASE("drag uses rotating atmosphere") {
  Vec3 a = drag_accel({7e6, 0, 0}, {0, 7500, 0}, 1e-12, 0.022);
  double vrel = 7500.0 - c::OMEGA_EARTH * 7e6;
  double expected = -0.5 * 1e-12 * 0.022 * vrel * vrel;
  CHECK(std::abs(a.y - expected) <= 1e-12 * std::abs(expected));
  CHECK(a.x == 0.0);
}

TEST_CASE("force model gravity only") {
  Ephemeris eph(make_world_epoch({3, 21, 12.0, 0.0}));
  OrbitForceModel fm{};
  fm.gravity = &egm();
  fm.degree = 36;
  fm.eph = &eph;
  fm.atm = nullptr;
  fm.sat = {0.022, 0.013};
  fm.third_body = false;
  fm.srp = false;
  fm.drag = false;
  State6 s{{6.9e6, 1.2e6, 2.0e6}, {-1000, 6500, 2000}};
  double t = 1234.5;
  double th = eph.earth_rotation_angle(t);
  Vec3 expected = ecef_to_eci(egm().accel_ecef(eci_to_ecef(s.r, th), 36), th);
  Vec3 a = fm.accel(t, s);
  CHECK(a.x == expected.x);
  CHECK(a.y == expected.y);
  CHECK(a.z == expected.z);
}

TEST_CASE("force model all terms") {
  Ephemeris eph(make_world_epoch({3, 21, 12.0, 0.0}));
  Atmosphere atm(eph, SolarCycle{});
  OrbitForceModel fm{&egm(), 36, &eph, &atm, {0.022, 0.013}};
  State6 s{{6.9e6, 1.2e6, 2.0e6}, {-1000, 6500, 2000}};
  Vec3 a = fm.accel(100.0, s);
  OrbitForceModel g = fm;
  g.third_body = g.srp = g.drag = false;
  Vec3 d = a - g.accel(100.0, s);
  CHECK(norm(d) > 0.0);
  CHECK(norm(d) < 1e-3);
  // zero ballistic coefficients skip atmosphere (null atm must be safe)
  OrbitForceModel z = fm;
  z.atm = nullptr;
  z.sat = {0.0, 0.0};
  Vec3 b = z.accel(100.0, s);
  z.third_body = false;
  CHECK(norm(b - z.accel(100.0, s)) > 0.0);
}
