#include "baseline.hpp"

namespace fts::d4 {

AscentSettings product_settings() {
  AscentSettings s;
  s.h_plan = kProductPlanStep;
  s.h_coast = kProductCoastFrame;
  s.amendment_0007 = true;
  s.coast_align = kProductCoastAlign;
  return s;
}

fts::d3::VehicleSpec example_vehicle(const std::string& rocket, double payload_kg) {
  fts::d3::VehicleSpec v = fts::d3::rocket_by_name(rocket);
  v.payload_mass = payload_kg;
  return v;
}

PlanConfig baseline_plan_config(const fts::d3::VehicleSpec& v, const Target& target, const AscentSettings& s) {
  PlanConfig c;
  c.vehicle = v;
  GuidanceConfig& g = c.guidance;
  g.target = target;
  g.h1 = s.h1;
  g.h_dir = s.h_dir;
  g.q_peg = s.q_peg;
  g.t_g = s.t_g;
  g.n_it = s.n_it;
  g.t_freeze = s.t_freeze;
  g.fairing_known = s.fairing_known;
  g.peg.gravity = s.gravity == 1 ? GravityPrediction::NumericJ2 : GravityPrediction::Kepler;
  g.peg_start_stage = s.peg_start_stage - 1;
  g.coast_align = s.coast_align;
  c.h_plan = s.h_plan;
  c.south = s.south;
  return c;
}

fts::d3::FlightConfig baseline_flight_config(const fts::d3::VehicleSpec& v, const PlanResult& pr,
                                             const AscentSettings& s) {
  fts::d3::FlightConfig fc = fts::d3::base_config(v);
  if (s.amendment_0007) fts::d3::apply_amendment_0007(fc);
  fc.restart_test = false;
  fc.t_max = 1e6;
  fc.azimuth_relative = pr.psi;
  fc.dt = fc.control_dt = s.dt;
  fc.log_dt = s.log_dt;
  return fc;
}

GuidanceConfig flight_guidance_config(const PlanConfig& pc, const PlanResult& pr) {
  GuidanceConfig gc = pc.guidance;
  gc.apogee_bias = pr.apogee_bias;
  gc.t_fairing_plan = pr.best.t_fairing;
  return gc;
}

void connect_guidance(fts::d3::Flight& fl, GuidedFlight& gf, const PlanResult& pr) {
  fl.set_guidance(&gf);
  fl.mutable_command().set_phase_times(pr.best.t_vertical, pr.best.t_hold_end);
}

}  // namespace fts::d4
