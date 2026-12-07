#include <doctest/doctest.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "fts/constants.hpp"
#include "fts/dop853.hpp"
#include "fts/elements.hpp"
#include "fts/gravity.hpp"
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

using namespace fts;

namespace {

void jacobi_test(double days) {
  static const GravityField g =
      GravityField::load_gfc(std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc", 36);
  const double w = c::OMEGA_EARTH;
  auto jacobi = [&](double t, const double* y) {
    const Vec3 r{y[0], y[1], y[2]};
    const Vec3 re = eci_to_ecef(r, w * t);
    return 0.5 * (y[3] * y[3] + y[4] * y[4] + y[5] * y[5]) - g.potential(re, 36) -
           w * (y[0] * y[4] - y[1] * y[3]);
  };
  Deriv f = [&](double t, const double* y, double* dy) {
    const Vec3 r{y[0], y[1], y[2]};
    const Vec3 a = ecef_to_eci(g.accel_ecef(eci_to_ecef(r, w * t), 36), w * t);
    dy[0] = y[3]; dy[1] = y[4]; dy[2] = y[5];
    dy[3] = a.x; dy[4] = a.y; dy[5] = a.z;
  };
  const State6 s0 = elements_to_rv({c::WGS84_A + 300e3, 0.001, 51.6 * c::DEG, 0, 0, 0}, c::GM_EARTH);
  double y[6] = {s0.r.x, s0.r.y, s0.r.z, s0.v.x, s0.v.y, s0.v.z};
  const double a = rv_to_elements(s0, c::GM_EARTH).a;
  const double H0 = jacobi(0, y);
  double h = 30.0;
  Dop853Stats st;
  const auto t0 = std::chrono::steady_clock::now();
  const double T = days * c::DAY;
  const double tend = dop853_integrate(f, 0.0, y, T, 1e-13, h, nullptr, st);
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const double da = 2 * a * a * (jacobi(T, y) - H0) / c::GM_EARTH;
  if (days > 100) std::printf("jacobi %.0f d: da=%+.5f m evals=%ld acc=%ld rej=%ld time=%.1fs\n", days, da,
              st.evaluations, st.accepted, st.rejected, secs);
  CHECK(tend == T);
  CHECK(std::abs(da) < (days > 100 ? 3.0 : 0.005));
}

}  // namespace

TEST_CASE("kepler orbit accuracy") {
  const double gm = c::GM_EARTH;
  const Elements el{7000e3, 0.1, 0.9, 0.3, 0.5, 0.0};
  const State6 s0 = elements_to_rv(el, gm);
  double y[6] = {s0.r.x, s0.r.y, s0.r.z, s0.v.x, s0.v.y, s0.v.z};
  Deriv f = [gm](double, const double* u, double* dy) {
    const double r2 = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    const double k = -gm / (r2 * std::sqrt(r2));
    dy[0] = u[3]; dy[1] = u[4]; dy[2] = u[5];
    dy[3] = k * u[0]; dy[4] = k * u[1]; dy[5] = k * u[2];
  };
  const double T = 10 * c::DAY;
  double h = 60.0;
  Dop853Stats st;
  dop853_integrate(f, 0.0, y, T, 1e-13, h, nullptr, st);
  Elements e2 = el;
  e2.mean_anomaly = std::fmod(std::sqrt(gm / (el.a * el.a * el.a)) * T, 2 * c::PI);
  const State6 ex = elements_to_rv(e2, gm);
  const double err = norm(Vec3{y[0] - ex.r.x, y[1] - ex.r.y, y[2] - ex.r.z});
  INFO("kepler 10d |dr| = ", err, " m evals=", st.evaluations);
  CHECK(err < 0.1);
}

TEST_CASE("jacobi integral 10 days") { jacobi_test(10); }

TEST_CASE("callback stops integration") {
  Deriv f = [](double, const double* u, double* dy) {
    const double r2 = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    const double k = -c::GM_EARTH / (r2 * std::sqrt(r2));
    dy[0] = u[3]; dy[1] = u[4]; dy[2] = u[5];
    dy[3] = k * u[0]; dy[4] = k * u[1]; dy[5] = k * u[2];
  };
  double y[6] = {7e6, 0, 0, 0, 7546, 0};
  double h = 30.0;
  Dop853Stats st;
  const double t = dop853_integrate(f, 0.0, y, 1000.0, 1e-13, h,
                                    [](double tt, const double*) { return tt <= 100.0; }, st);
  CHECK(st.stopped);
  CHECK(t > 100.0);
  CHECK(t < 100.0 + h);
}

TEST_SUITE("slow") {
  TEST_CASE("jacobi integral 20 years") { jacobi_test(7305); }
}

TEST_CASE("NaN derivative throws instead of hanging") {
  long calls = 0;
  Deriv f = [&](double, const double*, double* dy) {
    ++calls;
    for (int i = 0; i < 6; ++i) dy[i] = std::nan("");
  };
  double y[6] = {7e6, 0, 0, 0, 7.5e3, 0};
  double h = 30;
  Dop853Stats st;
  CHECK_THROWS_AS(dop853_integrate(f, 0, y, 1000, 1e-10, h, {}, st), std::runtime_error);
  CHECK(calls < 10000);
}

TEST_CASE("invalid step size or interval is rejected") {
  Deriv f = [](double, const double* y, double* dy) {
    for (int i = 0; i < 3; ++i) dy[i] = y[i + 3];
    for (int i = 3; i < 6; ++i) dy[i] = 0;
  };
  double y[6] = {7e6, 0, 0, 0, 7.5e3, 0};
  Dop853Stats st;
  double h = 0.0;
  CHECK_THROWS_AS(dop853_integrate(f, 0, y, 1000, 1e-10, h, {}, st), std::runtime_error);
  h = -30.0;
  CHECK_THROWS_AS(dop853_integrate(f, 0, y, 1000, 1e-10, h, {}, st), std::runtime_error);
  h = 30.0;
  CHECK_THROWS_AS(dop853_integrate(f, 1000, y, 0, 1e-10, h, {}, st), std::runtime_error);
  CHECK_THROWS_AS(dop853_integrate(f, 0, y, std::nan(""), 1e-10, h, {}, st), std::runtime_error);
}
