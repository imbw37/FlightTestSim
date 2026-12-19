#pragma once
#include "fts/atmosphere.hpp"

namespace fts::sim {

enum class RocketId { A, B };
enum class TargetKind { Circular, Elliptical };
// Solution of the launch-direction formula (D4 SPEC 3.4): the ascending (north) or the
// descending (south) pass over the target plane.
enum class LaunchSolution { North, South };

// Target altitudes are orbit altitudes (altitude_ref.hpp). An elliptical target uses both the
// perigee and the apogee altitude.
struct MissionInputs {
  RocketId rocket = RocketId::A;
  double payload_kg = 300;
  double site_lat_deg = 35.0, site_lon_deg = 127.0;
  int month = 3, day = 21;
  double local_solar_hour = 12.0;
  TargetKind kind = TargetKind::Circular;
  double alt_km = 500, perigee_km = 250, apogee_km = 35786, incl_deg = 51.6;
  LaunchSolution launch = LaunchSolution::North;
  double drag_bc = 0.022, srp_bc = 0.013;
  SolarCycle solar{};
  double orbit_days = 365;
};

}  // namespace fts::sim
