#pragma once
// Vehicle description for the D3 experiment (decision 0004 values) and the stack layout.
//
// Stations: s [m] is measured rearward from the nose tip of the FULL stack (lift-off
// configuration). A configuration (after staging or fairing separation) uses its own front
// end as s = 0; MassModel and DistributedAero convert with Configuration::front_station.
#include <string>
#include <vector>

namespace fts::d3 {

struct StageSpec {
  std::string name;
  double length = 0;          // [m]
  double dry_mass = 0;        // structure [kg]
  double prop_mass = 0;       // propellant [kg]
  double thrust_vac = 0;      // [N]
  double isp_vac = 0;         // [s]
  double isp_sl = 0;          // [s]; 0 = vacuum-only engine
  double engine_section = 0;  // e [m], engine + interstage at the lower end (decision 0004)
  // Optional overrides (tests): nozzle exit radius < 0 means "from decision 0005 2.1".
  double exit_radius_override = -1;
};

struct VehicleSpec {
  std::string name;
  double diameter = 0;
  double fairing_length = 0;  // tangent-ogive nose; 0 = no fairing (test bodies)
  double fairing_mass = 0;    // structure
  double payload_mass = 0;    // inside the fairing (uniform in the ogive volume)
  double prop_density = 1023.5;  // kg/m^3 (decision 0004 mixture)
  std::vector<StageSpec> stages;  // index 0 = stage 1 (bottom)
  // Target used for the launch direction (decision 0004 / plan 2).
  double target_altitude = 0;     // [m], circular orbit
  double target_inclination = 0;  // [rad]
  double target_speed = 0;        // [m/s] injection speed (decision 0004 table)

  double radius() const { return 0.5 * diameter; }
  double area() const;
  int n_stages() const { return static_cast<int>(stages.size()); }
  // Station of the top of stage k in the full stack.
  double stage_top(int k) const;
  double stage_bottom(int k) const { return stage_top(k) + stages[k].length; }
  double full_length() const;
};

// Nozzle exit area (decision 0005 2.1): from thrust for stages with a sea-level Isp, 0.8 S
// for vacuum-only stages.
double nozzle_exit_area(const VehicleSpec& v, int stage);
double nozzle_exit_radius(const VehicleSpec& v, int stage);

// Which parts are attached: stages bottom..N-1 and the fairing if attached.
struct Configuration {
  int bottom = 0;
  bool fairing = true;
  // Station (full-stack s) of the configuration's front end. The payload stays in the
  // ogive region after the fairing separates, so the front end does not move.
  double front_station(const VehicleSpec& /*v*/) const { return 0.0; }
  double length(const VehicleSpec& v) const { return v.stage_bottom(bottom) - front_station(v); }
  bool operator==(const Configuration& o) const { return bottom == o.bottom && fairing == o.fairing; }
};

VehicleSpec rocket_a();  // small 2-stage, 300 kg payload, 500 km 51.6 deg
VehicleSpec rocket_b();  // medium 3-stage, 5 t LEO payload, 400 km 51.6 deg

}  // namespace fts::d3
