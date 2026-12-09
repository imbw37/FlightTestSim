#include "fts/sim/provisional.hpp"

#include <cmath>
#include <numbers>

#include "fts/constants.hpp"
#include "vehicle.hpp"

namespace fts::sim {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kEquatorialRadius = 6378137.0;  // m

struct Provisional {
  double kick_deg, tau, gimbal_deg, gimbal_rate_dps;
};

// Plan Global Constraints, "잠정 제어 값".
constexpr Provisional kA{1.6892, 0.0729, 2.573, 12.52};
constexpr Provisional kB{1.5160, 0.0669, 4.917, 18.93};
}  // namespace

fts::d3::WorldConfig world_config(const MissionInputs& in, const std::string& gravity_file) {
  fts::d3::WorldConfig c;
  c.site.lat = in.site_lat_deg * kDeg;
  c.site.lon = in.site_lon_deg * kDeg;
  c.month = in.month;
  c.day = in.day;
  c.local_solar_hour = in.local_solar_hour;
  c.solar = in.solar;
  c.gravity_file = gravity_file;
  return c;
}

fts::d3::FlightConfig provisional_flight_config(const MissionInputs& in, const fts::d3::World&) {
  const bool a = in.rocket == RocketId::A;
  const Provisional& p = a ? kA : kB;
  fts::d3::FlightConfig c;
  c.vehicle = a ? fts::d3::rocket_a() : fts::d3::rocket_b();
  c.vehicle.payload_mass = in.payload_kg;
  const double alt_m = (in.kind == TargetKind::Circular ? in.alt_km : in.perigee_km) * 1e3;
  c.vehicle.target_altitude = alt_m;
  c.vehicle.target_inclination = in.incl_deg * kDeg;
  c.vehicle.target_speed = std::sqrt(fts::c::GM_EARTH / (kEquatorialRadius + alt_m));

  c.ctl.zeta = 0.7;
  c.ctl.wn_min = 2.0;
  c.ctl.wn_aero_ratio = 3.0;
  c.ctl.integral_ratio = 0.25;
  c.ctl.rcs_wn = 2.0;
  c.ctl.rcs_zeta = 0.7;
  c.gimbal = {p.tau, p.gimbal_rate_dps * kDeg, p.gimbal_deg * kDeg};
  c.rcs.pitch_yaw = {1e9, 1e9, 1e9};
  c.rcs.roll = {1e9, 1e9, 1e9};
  c.cmd.kick_angle = p.kick_deg * kDeg;
  c.dist = {};  // no disturbances
  c.restart_test = false;
  return c;
}

const std::vector<ProvisionalValue>& provisional_table() {
  static const std::vector<ProvisionalValue> t = {
      {"기울이기 각 θ_k", "1.6892°", "1.5160°"},
      {"구동기 시정수 τ_a", "0.0729 s", "0.0669 s"},
      {"짐벌 최대각", "2.573°", "4.917°"},
      {"짐벌 최대 각속도", "12.52°/s", "18.93°/s"},
      {"분사기 최대 토크", "제한 없음", "제한 없음"},
      {"제어 설계", "ζ 0.7, wn_min 2.0, κ 3.0, 적분 0.25, 분사기 wn 2.0 ζ 0.7",
       "ζ 0.7, wn_min 2.0, κ 3.0, 적분 0.25, 분사기 wn 2.0 ζ 0.7"},
  };
  return t;
}

}  // namespace fts::sim
