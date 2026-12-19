#include "vehicle.hpp"

#include <cmath>
#include <numbers>

namespace fts::d3 {

namespace {
constexpr double kP0 = 101325.0;  // Pa (decision 0005 2.1)
constexpr double kDeg = std::numbers::pi / 180.0;
}  // namespace

double VehicleSpec::area() const { return std::numbers::pi * radius() * radius(); }

double VehicleSpec::stage_top(int k) const {
  double s = fairing_length;
  for (int i = n_stages() - 1; i > k; --i) s += stages[i].length;
  return s;
}

double VehicleSpec::full_length() const { return stage_bottom(0); }

double nozzle_exit_area(const VehicleSpec& v, int stage) {
  const StageSpec& s = v.stages[stage];
  if (s.exit_radius_override >= 0) return std::numbers::pi * s.exit_radius_override * s.exit_radius_override;
  if (s.isp_sl > 0) {
    const double f_sl = s.thrust_vac * s.isp_sl / s.isp_vac;
    return (s.thrust_vac - f_sl) / kP0;
  }
  return 0.8 * v.area();  // vacuum-only stage [가정, decision 0005 2.1]
}

double nozzle_exit_radius(const VehicleSpec& v, int stage) {
  return std::sqrt(nozzle_exit_area(v, stage) / std::numbers::pi);
}

VehicleSpec rocket_a() {
  VehicleSpec v;
  v.name = "A";
  v.diameter = 1.4;
  v.fairing_length = 3.0;
  v.fairing_mass = 120;
  v.payload_mass = 300;
  v.stages = {{"stage 1", 11.6, 1250, 14500, 286e3, 312, 285, 1.5},
              {"stage 2", 3.2, 260, 2600, 32e3, 345, 0, 1.4}};
  v.target_altitude = 500e3;
  v.target_inclination = 51.6 * kDeg;
  v.target_speed = 7612.6;
  return v;
}

VehicleSpec rocket_b() {
  VehicleSpec v;
  v.name = "B";
  v.diameter = 3.0;
  v.fairing_length = 8.0;
  v.fairing_mass = 900;
  v.payload_mass = 5000;
  v.stages = {{"stage 1", 22.0, 9000, 125000, 2600e3, 312, 285, 3.0},
              {"stage 2", 7.6, 2600, 30000, 480e3, 345, 0, 3.0},
              {"stage 3", 2.9, 700, 6000, 80e3, 345, 0, 2.0}};
  v.target_altitude = 400e3;
  v.target_inclination = 51.6 * kDeg;
  v.target_speed = 7668.6;
  return v;
}

}  // namespace fts::d3
