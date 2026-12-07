#include <doctest/doctest.h>

#include <cmath>
#include <stdexcept>
#include <string>

#include "fts/constants.hpp"
#include "fts/scenario_json.hpp"

using namespace fts;

namespace {
template <class F>
void expect_named(F&& f, const char* name) {
  try {
    f();
    FAIL("expected std::invalid_argument naming " << name);
  } catch (const std::invalid_argument& e) {
    CHECK_MESSAGE(std::string(e.what()).find(name) != std::string::npos, e.what());
  }
}
}  // namespace

TEST_CASE("example scenario parses") {
  OrbitScenario sc = scenario_from_json(example_scenario_json());
  const auto& s = sc.initial;
  double r = std::sqrt(s.r.x * s.r.x + s.r.y * s.r.y + s.r.z * s.r.z);
  CHECK(std::fabs(r - c::WGS84_A - 600e3) < 1.0);
  CHECK(sc.gravity_degree == 36);
  CHECK(sc.rtol == 1e-13);
  CHECK(sc.max_days == 7305);
}

TEST_CASE("perigee below 120 km is rejected") {
  auto j = example_scenario_json();
  j["orbit"]["perigee_alt_km"] = 100;
  expect_named([&] { scenario_from_json(j); }, "perigee_alt_km");
}

TEST_CASE("invalid scenario fields are named") {
  auto j = example_scenario_json();
  j["orbit"]["apogee_alt_km"] = 500;
  expect_named([&] { scenario_from_json(j); }, "apogee_alt_km");
  j = example_scenario_json();
  j["orbit"]["inclination_deg"] = 200;
  expect_named([&] { scenario_from_json(j); }, "inclination_deg");
  j = example_scenario_json();
  j["start"]["month"] = 2;
  j["start"]["day"] = 29;
  expect_named([&] { scenario_from_json(j); }, "day");
  j = example_scenario_json();
  j["satellite"]["drag_bc_m2_per_kg"] = -1;
  expect_named([&] { scenario_from_json(j); }, "drag_bc_m2_per_kg");
  j = example_scenario_json();
  j["mode"] = "full";
  expect_named([&] { scenario_from_json(j); }, "mode");
  j = example_scenario_json();
  j["orbit"].erase("perigee_alt_km");
  expect_named([&] { scenario_from_json(j); }, "perigee_alt_km");
  j = example_scenario_json();
  j["orbit"]["raan_deg"] = "x";
  expect_named([&] { scenario_from_json(j); }, "raan_deg");
}

TEST_CASE("optional sections default") {
  auto j = example_scenario_json();
  j.erase("environment");
  j["numerics"] = nlohmann::json::object();
  j["satellite"].erase("srp_bc_m2_per_kg");
  OrbitScenario sc = scenario_from_json(j);
  CHECK(sc.solar.f_min == 70);
  CHECK(sc.solar.ap == 15);
  CHECK(sc.sat.srp_bc == 0.013);
  CHECK(sc.max_days == 7305);
}
