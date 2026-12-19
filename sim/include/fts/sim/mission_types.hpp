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
// Design 4.1: a rocket launch, or a satellite alone in an orbit given by its elements (no rocket).
enum class MissionMode { Launch, SatelliteOnly };
// The satellite-only mode's orbit (the fields of fts_orbit's "satellite_only" scenario): altitudes
// from the equatorial radius, angles in degrees. The start time is month/day/local_solar_hour of
// MissionInputs, read as the Greenwich local solar time.
struct SatelliteOrbitInputs {
  double perigee_km = 500, apogee_km = 500, incl_deg = 51.6, raan_deg = 0, argp_deg = 0, mean_anomaly_deg = 0;
};

// Optional test disturbances of the 6DOF flight (decision 0006 section 2.8), all off by default.
// The values stay when a disturbance is switched off (the screen keeps them); only switched-on
// disturbances are flown and checked (check_disturbances). The planner does not know them.
enum class GustModel { None, Classical, Model1997 };
struct DisturbanceInputs {
  bool misalign_on = false;      // thrust misalignment, the same on every stage's engine
  double misalign_deg = 0.40;    // 0 .. 0.40
  double misalign_az_deg = 90;   // direction of the tilt from the body pitch axis
  bool sep_rate_on = false;      // body rates added after each stage separation
  double sep_pitch_dps = 2.0, sep_yaw_dps = 2.0;  // -2 .. 2 each
  GustModel gust = GustModel::None;
  double gust_size_m = 300;      // classical: thickness 60 .. 300; 1997 model: half-width 150 or 300
  double gust_base_km = 8;       // geodetic base altitude 2 .. 14 (worst case found: A 8, B 6)
  double gust_dir_deg = 90;      // where it blows to, from the launch azimuth (90: crosswind)
};

struct MissionInputs {
  MissionMode mode = MissionMode::Launch;
  SatelliteOrbitInputs sat;  // SatelliteOnly only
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
  DisturbanceInputs dist;
};

}  // namespace fts::sim
