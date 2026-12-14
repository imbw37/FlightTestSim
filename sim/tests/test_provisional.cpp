#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <string>

#include "fts/sim/provisional.hpp"

using namespace fts;
using namespace fts::sim;

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;

const d3::World& test_world() {
  static const d3::World w(world_config(MissionInputs{}, std::string(FTS_DATA_DIR) + "/gravity/EGM2008_120.gfc"));
  return w;
}
}  // namespace

TEST_CASE("provisional values match the plan table") {
  MissionInputs in;
  in.rocket = RocketId::A;
  auto a = provisional_flight_config(in, test_world());
  CHECK(a.cmd.kick_angle == doctest::Approx(1.6892 * kDeg).epsilon(1e-9));
  CHECK(a.gimbal.tau == doctest::Approx(0.0729).epsilon(1e-9));
  CHECK(a.gimbal.rate_max == doctest::Approx(12.52 * kDeg).epsilon(1e-9));
  CHECK(a.gimbal.angle_max == doctest::Approx(2.573 * kDeg).epsilon(1e-9));
  CHECK(a.ctl.zeta == doctest::Approx(0.7));
  CHECK(a.ctl.wn_min == doctest::Approx(2.0));
  CHECK(a.ctl.wn_aero_ratio == doctest::Approx(3.0));
  CHECK(a.ctl.integral_ratio == doctest::Approx(0.25));
  CHECK(a.ctl.rcs_wn == doctest::Approx(2.0));
  CHECK(a.ctl.rcs_zeta == doctest::Approx(0.7));
  CHECK(a.rcs.pitch_yaw[0] == 1e9);
  CHECK(a.rcs.roll[0] == 1e9);
  CHECK(a.vehicle.target_speed == 2013.6);  // launch-azimuth speed (Ruling 8)

  in.rocket = RocketId::B;
  in.payload_kg = 5000;
  auto b = provisional_flight_config(in, test_world());
  CHECK(b.cmd.kick_angle == doctest::Approx(1.5160 * kDeg).epsilon(1e-9));
  CHECK(b.gimbal.tau == doctest::Approx(0.0669).epsilon(1e-9));
  CHECK(b.gimbal.rate_max == doctest::Approx(18.93 * kDeg).epsilon(1e-9));
  CHECK(b.gimbal.angle_max == doctest::Approx(4.917 * kDeg).epsilon(1e-9));
  CHECK(b.vehicle.target_speed == 2230.9);
}

TEST_CASE("payload and target flow into the config") {
  MissionInputs in;
  in.payload_kg = 400;
  in.alt_km = 600;
  in.incl_deg = 98.0;
  auto c = provisional_flight_config(in, test_world());
  CHECK(c.vehicle.payload_mass == 400);
  CHECK(c.vehicle.target_altitude == doctest::Approx(600e3));
  CHECK(c.vehicle.target_inclination == doctest::Approx(98.0 * kDeg));
  // the launch-azimuth speed is the provisional per-rocket constant, not the circular speed
  CHECK(c.vehicle.target_speed == 2013.6);
  CHECK_FALSE(c.restart_test);
  CHECK(c.dist.gust_speed == 0);
  CHECK(c.dist.misalign_angle == 0);
  CHECK(c.vehicle.name == "A");

  in.kind = TargetKind::Elliptical;
  in.perigee_km = 250;
  auto e = provisional_flight_config(in, test_world());
  CHECK(e.vehicle.target_altitude == doctest::Approx(250e3));
}

TEST_CASE("world config carries site and date") {
  MissionInputs in;
  in.site_lat_deg = 28.5;
  in.site_lon_deg = -80.6;
  in.month = 6;
  in.day = 15;
  in.local_solar_hour = 9.5;
  in.solar.f_max = 200;
  auto w = world_config(in, "g.gfc");
  CHECK(w.site.lat == doctest::Approx(28.5 * kDeg));
  CHECK(w.site.lon == doctest::Approx(-80.6 * kDeg));
  CHECK(w.month == 6);
  CHECK(w.day == 15);
  CHECK(w.local_solar_hour == doctest::Approx(9.5));
  CHECK(w.solar.f_max == doctest::Approx(200));
  CHECK(w.gravity_file == "g.gfc");
}

TEST_CASE("provisional table lists both rockets") {
  const auto& t = provisional_table();
  CHECK(t.size() >= 6);
  for (const auto& r : t) CHECK_FALSE(r.name.empty());
  const bool has_azimuth_speed = std::any_of(t.begin(), t.end(), [](const ProvisionalValue& r) {
    return r.name.find("방위각") != std::string::npos && r.a.find("2,013.6") != std::string::npos &&
           r.b.find("2,230.9") != std::string::npos;
  });
  CHECK(has_azimuth_speed);
}
