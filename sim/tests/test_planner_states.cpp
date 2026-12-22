// PlanConfig::record_states (validation, experiments/validation/ascent_as512): off by default,
// does not change the flight, and spans the flight.
#include <doctest/doctest.h>

#include <cmath>
#include <cstring>
#include <string>

#include "baseline.hpp"
#include "environment.hpp"
#include "planner.hpp"
#include "world.hpp"

using namespace fts;

namespace {
constexpr double kDeg = 3.14159265358979323846 / 180.0;

struct Setup {
  d3::World world;
  d4::WorldEnvironment env;
  d4::PlanConfig pc;
  Setup()
      : world([] {
          d3::WorldConfig w;
          w.site.lat = 28.5 * kDeg;
          w.site.lon = -80.6 * kDeg;
          w.gravity_file = std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc";
          return w;
        }()),
        env(world) {
    const d3::VehicleSpec v = d4::example_vehicle("B", 5000);
    d4::Target tg;
    tg.h_c = 400e3;
    tg.inc = 51.6 * kDeg;
    pc = d4::baseline_plan_config(v, tg, d4::product_settings());
    pc.theta_k = 2.5 * kDeg;
    pc.psi = d4::launch_info(pc, env).psi;
  }
};

const Setup& setup() {
  static const Setup s;
  return s;
}
}  // namespace

TEST_CASE("plan state record is off by default") {
  CHECK_FALSE(d4::PlanConfig{}.record_states);
  const d4::PlanFlight f = d4::fly_plan(setup().pc, setup().env);
  CHECK(f.states.empty());
}

TEST_CASE("state record does not change the flight") {
  d4::PlanConfig on = setup().pc;
  on.record_states = true;
  const d4::PlanFlight a = d4::fly_plan(setup().pc, setup().env);
  const d4::PlanFlight b = d4::fly_plan(on, setup().env);
  REQUIRE(a.ok);
  CHECK(std::memcmp(&a.r_end, &b.r_end, sizeof(Vec3)) == 0);
  CHECK(std::memcmp(&a.v_end, &b.v_end, sizeof(Vec3)) == 0);
  CHECK(a.t_end == b.t_end);
  CHECK(a.mass_end == b.mass_end);
  CHECK(a.steps == b.steps);
}

TEST_CASE("state record spans the flight") {
  d4::PlanConfig on = setup().pc;
  on.record_states = true;
  const d4::PlanFlight f = d4::fly_plan(on, setup().env);
  REQUIRE(f.ok);
  REQUIRE(f.states.size() > 100);
  CHECK(f.states.front().t == 0.0);
  CHECK(f.states.back().t == f.t_end);
  CHECK(std::memcmp(&f.states.back().r, &f.r_end, sizeof(Vec3)) == 0);
  CHECK(f.states.back().mass == f.mass_end);
  bool t_ok = true, m_ok = true;
  for (size_t k = 1; k < f.states.size(); ++k) {
    t_ok = t_ok && f.states[k].t >= f.states[k - 1].t;
    m_ok = m_ok && f.states[k].mass <= f.states[k - 1].mass + 1e-9;
  }
  CHECK(t_ok);
  CHECK(m_ok);
}
