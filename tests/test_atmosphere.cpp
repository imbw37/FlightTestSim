#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "fts/atmosphere.hpp"
#include "fts/constants.hpp"

extern "C" {
#include "nrlmsise-00.h"
}

using namespace fts;

namespace {
Geodetic geo(double lat_deg, double lon_deg, double h) {
  return {lat_deg * c::DEG, lon_deg * c::DEG, h};
}
}  // namespace

TEST_CASE("official NRLMSISE-00 test output") {
  // Inputs copied from third_party/nrlmsise00/nrlmsise-00_test.c (gtd7, cgs units).
  nrlmsise_output output[17];
  nrlmsise_input input[17];
  nrlmsise_flags flags;
  ap_array aph;
  for (int i = 0; i < 7; i++) aph.a[i] = 100;
  flags.switches[0] = 0;
  for (int i = 1; i < 24; i++) flags.switches[i] = 1;
  for (int i = 0; i < 17; i++) {
    input[i].doy = 172;
    input[i].year = 0;
    input[i].sec = 29000;
    input[i].alt = 400;
    input[i].g_lat = 60;
    input[i].g_long = -70;
    input[i].lst = 16;
    input[i].f107A = 150;
    input[i].f107 = 150;
    input[i].ap = 4;
    input[i].ap_a = nullptr;
  }
  input[1].doy = 81;
  input[2].sec = 75000;
  input[2].alt = 1000;
  input[3].alt = 100;
  input[10].alt = 0;
  input[11].alt = 10;
  input[12].alt = 30;
  input[13].alt = 50;
  input[14].alt = 70;
  input[16].alt = 100;
  input[4].g_lat = 0;
  input[5].g_long = 0;
  input[6].lst = 4;
  input[7].f107A = 70;
  input[8].f107 = 180;
  input[9].ap = 40;
  input[15].ap_a = &aph;
  input[16].ap_a = &aph;
  for (int i = 0; i < 15; i++) gtd7(&input[i], &flags, &output[i]);
  flags.switches[9] = -1;
  for (int i = 15; i < 17; i++) gtd7(&input[i], &flags, &output[i]);

  std::ifstream f(std::string(FTS_TEST_DATA_DIR) + "/nrlmsise00_reference.txt");
  REQUIRE(f.good());
  int count = 0;
  for (int i = 0; i < 17; i++) {
    double ref[11];
    for (double& v : ref) {
      REQUIRE((f >> v));
    }
    double got[11];
    for (int j = 0; j < 9; j++) got[j] = output[i].d[j];
    got[9] = output[i].t[0];
    got[10] = output[i].t[1];
    for (int j = 0; j < 11; j++) {
      CAPTURE(i);
      CAPTURE(j);
      if (ref[j] == 0.0) {
        CHECK(std::fabs(got[j]) < 1e-30);
      } else {
        CHECK(std::fabs(got[j] - ref[j]) / std::fabs(ref[j]) < 1e-6);
      }
      count++;
    }
  }
  CHECK(count == 187);
}

TEST_CASE("sea level") {
  AtmosphereState s = msis(geo(45, 0, 0), 80, 43200, 150, 4);
  CHECK(std::fabs(s.rho - 1.2360) < 1e-4);
  CHECK(std::fabs(s.temperature - 283.865) < 0.01);
  CHECK(s.pressure > 0);
  CHECK(s.sound_speed > 300);
  CHECK(s.sound_speed < 360);
}

TEST_CASE("solar activity ratio at 400 km") {
  double hi = msis(geo(45, 0, 400e3), 80, 43200, 250, 4).rho;
  double lo = msis(geo(45, 0, 400e3), 80, 43200, 70, 4).rho;
  CHECK(std::fabs(hi / lo - 13.802) < 0.01);
}

TEST_CASE("msis at 50000 km is finite and positive") {
  double rho = msis(geo(45, 0, 50000e3), 80, 43200, 150, 15).rho;
  CHECK(std::isfinite(rho));
  CHECK(rho > 0);
  CHECK(std::fabs(rho - 4.048e-19) / 4.048e-19 < 1e-3);
}

TEST_CASE("day of year is continuous") {
  double prev = msis(geo(45, 0, 400e3), 1.0, 43200, 150, 15).rho;
  double worst = 0;
  for (int k = 1; k <= 364000; k++) {
    double rho = msis(geo(45, 0, 400e3), 1.0 + k * 0.001, 43200, 150, 15).rho;
    worst = std::max(worst, std::fabs(rho - prev) / prev);
    prev = rho;
  }
  CHECK(worst < 1e-5);
}

TEST_SUITE("slow") {
  TEST_CASE("altitude continuity") {
    const double seams[] = {72500.0, 123435.0, 160000.0};
    for (double f107 : {70.0, 250.0}) {
      double prev = std::log(msis(geo(45, 0, 0), 80, 43200, f107, 4).rho);
      double worst_smooth = 0, worst_seam = 0;
      for (int m = 1; m <= 1000000; m++) {
        double lr = std::log(msis(geo(45, 0, m), 80, 43200, f107, 4).rho);
        double d = std::fabs(lr - prev);
        prev = lr;
        bool near = false;
        for (double s : seams)
          if (std::fabs(m - s) <= 2.0 + 1e-9) near = true;
        if (near) {
          worst_seam = std::max(worst_seam, d);
        } else {
          worst_smooth = std::max(worst_smooth, d);
        }
      }
      MESSAGE("F10.7 " << f107 << ": smooth max " << worst_smooth << ", seam max " << worst_seam);
      CHECK(worst_seam < 1e-2);
      CHECK(worst_smooth < 2.5e-4);
    }
  }
}

TEST_CASE("solar cycle shape") {
  const double year = 365.25 * c::DAY;
  SolarCycle s;
  CHECK(s.f107(0) == doctest::Approx(70).epsilon(1e-12));
  CHECK(s.f107(4 * year) == doctest::Approx(180).epsilon(1e-9));
  CHECK(s.f107(11 * year) == doctest::Approx(70).epsilon(1e-9));
  SolarCycle p;
  p.phase0 = 4.0 / 11.0;
  CHECK(p.f107(0) == doctest::Approx(180).epsilon(1e-12));
  double worst = 0;
  for (double t = 0; t < 22 * year; t += c::DAY)
    worst = std::max(worst, std::fabs(s.f107(t + c::DAY) - s.f107(t)));
  CHECK(worst < 0.2);
}

TEST_CASE("inputs follow the world") {
  Ephemeris eph(make_world_epoch({3, 21, 12.0, 0.0}));
  Atmosphere atm(eph, SolarCycle{});
  double theta = eph.earth_rotation_angle(0);
  Vec3 r = ecef_to_eci(Vec3{c::WGS84_A + 400e3, 0, 0}, theta);
  MsisInputs in = atm.inputs(0, r);
  CHECK(std::fabs(in.doy - 80.5) < 1e-6);
  CHECK(std::fabs(in.ut_seconds - 43200) < 1e-6);
  CHECK(std::fabs(in.lst_hours - 12.0) < 1e-6);
  CHECK(std::fabs(in.g.h - 400e3) < 1.0);
  AtmosphereState s = atm.at(0, r);
  CHECK(s.rho > 0);
}

TEST_CASE("SolarCycle shifted matches f107 at t") {
  SolarCycle s;
  s.phase0 = 0.3;
  const double year = 365.25 * c::DAY;
  for (double T : {12345.6, 3 * year}) CHECK(s.shifted(T).f107(0) == doctest::Approx(s.f107(T)).epsilon(1e-9));
}
