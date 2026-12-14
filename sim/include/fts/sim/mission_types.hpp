#pragma once
#include "fts/atmosphere.hpp"

namespace fts::sim {

enum class RocketId { A, B };
enum class TargetKind { Circular, Elliptical };

struct MissionInputs {
  RocketId rocket = RocketId::A;
  double payload_kg = 300;
  double site_lat_deg = 35.0, site_lon_deg = 127.0;
  int month = 3, day = 21;
  double local_solar_hour = 12.0;
  TargetKind kind = TargetKind::Circular;
  double alt_km = 500, perigee_km = 250, apogee_km = 35786, incl_deg = 51.6;
  double drag_bc = 0.022, srp_bc = 0.013;
  SolarCycle solar{};
  double orbit_days = 365;
};

}  // namespace fts::sim
