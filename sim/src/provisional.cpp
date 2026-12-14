#include "fts/sim/provisional.hpp"

#include <numbers>

#include "vehicle.hpp"

namespace fts::sim {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;

struct Provisional {
  double kick_deg, tau, gimbal_deg, gimbal_rate_dps;
  double azimuth_speed;  // [m/s] speed argument of d3::launch_azimuth (VehicleSpec::target_speed)
};

// Plan Global Constraints, "잠정 제어 값", and the launch-azimuth speed (controller Ruling 8).
//
// Launch-azimuth speed: the D3 formula tan b_R = (v sin b_I - v_eq) / (v cos b_I) gives
// the Earth-relative azimuth that turns into the inertial azimuth b_I once the inertial speed
// is v. With v = circular orbital speed (~7.6 km/s) the orbit plane came out about 3.6 deg
// below the target: D3 fixes the plane when the command switches from the air-relative to
// the inertial velocity direction (q < 1 kPa), where Earth's eastward 381 m/s (35 deg N) is a
// much larger share of the speed. Source (default flights, default site, target 51.6 deg,
// measured 2026-12-09):
//   - inertial speed at that switch: A 1,848 m/s (t 122.8 s), B 1,877 m/s (t 127.1 s);
//   - with those, the osculating inclination at last-stage ignition was A 52.04, B 52.46 deg;
//   - one secant step in 1/v (with the circular-speed runs: A 47.96, B 48.36 deg) gives
//     A 2,013.6 m/s -> 51.53 deg, B 2,230.9 m/s -> 51.49 deg at last-stage ignition.
// Provisional: other sites, inclinations and payloads are approximate; the temporary
// guidance removes the residual plane error in the last stage's burns.
constexpr Provisional kA{1.6892, 0.0729, 2.573, 12.52, 2013.6};
constexpr Provisional kB{1.5160, 0.0669, 4.917, 18.93, 2230.9};
}  // namespace

fts::d3::WorldConfig world_config(const MissionInputs& in, const std::filesystem::path& gravity_file) {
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
  c.vehicle.target_speed = p.azimuth_speed;  // launch azimuth only (see kA / kB)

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
      {"발사 방위각 계산 속도 (기본 비행에서 관성 속도 방향 전환 때의 관성 속도를 재고, 마지막 단 점화 때 "
       "경사각이 51.6°가 되도록 한 번 보정)",
       "2,013.6 m/s (측정 1,848 m/s)", "2,230.9 m/s (측정 1,877 m/s)"},
  };
  return t;
}

}  // namespace fts::sim
