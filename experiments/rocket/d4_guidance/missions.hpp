#pragma once
// Missions and the run of one ascent (pre-launch planning + 6DOF guided flight) for the D4
// experiment, with the settings that the experiment stages vary ("key=value").
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "baseline.hpp"
#include "environment.hpp"
#include "planner.hpp"

namespace fts::d4 {

struct Mission {
  std::string name;
  std::string rocket;   // "A" or "B"
  double payload = 0;   // [kg]
  Target target;
  double site_lat_deg = 35.0;  // geodetic
  bool test_rocket = false;    // V13 test rocket (B with a small stage 3)
};
// A500, A1200, B400, BGTO (reference); R400, RGTO (V13 test rocket); A800x1500 (V15).
// Optional suffix "@<payload kg>" overrides the payload, e.g. "R400@500".
// Generic: <A|B><h km>-<inc deg> (circular) or <A|B><hp km>x<ha km>-<inc deg> (ellipse), site 35 N,
// payload of decision 0004 (A 300 kg, B 5 t LEO / 1.5 t ellipse), e.g. "A800-97.6", "A300x1000-51.6".
Mission mission_by_name(const std::string& name);
std::vector<std::string> reference_missions();

struct RunSettings {
  // planner
  double h_plan = 0.01;
  bool south = false;
  double theta_fixed_deg = -1;  // >= 0: no search
  double bias_fixed = 1e300;    // < 1e299: no bias iteration
  SearchSettings search;
  // guidance (SPEC 9.4 baseline)
  double q_peg = 1000.0, t_g = 1.0, t_freeze = 5.0, h1 = 200e3, h_dir = 250e3;
  int n_it = 10;
  int gravity = 0;  // 0 K, 1 N
  bool fairing_known = false;
  int peg_start_stage = 2;  // 1-based stage whose ignition starts the PEG
  // 6DOF
  bool sixdof = true;
  double dt = 1e-3;       // integration and control step
  double h_coast = 1e-3;  // guided-coast frame
  double log_dt = -1;
  bool orbit_check = true;  // one orbit after t_f (a, e excursions, reported)
  // mission overrides (stage F / X)
  double site_lat_deg = 1e300;  // < 1e299: geodetic site latitude
  double payload = -1;          // >= 0: payload [kg]
  bool inc_due_east = false;    // inclination = geocentric latitude of the site (due east)
  std::vector<std::string> d3_settings;  // "key=value" of the D3 flight configuration (disturbances)
  bool keep_integrator_restart = false;  // variant: gimbal integrator kept across the restart coast
  double coast_align = -1;  // variant: GuidanceConfig::coast_align [s] (< 0: as first written)
};
void apply_run_setting(RunSettings& s, const std::string& kv);

// One world per site latitude and process (NRLMSISE-00 is single-threaded).
const fts::d3::World& world_for(double site_lat_deg);

PlanConfig plan_config(const Mission& m, const RunSettings& s);
fts::d3::VehicleSpec mission_vehicle(const Mission& m);
// Test rocket of V13 (SPEC 11, revision 1): B with stage 3 cut to 500 kg propellant and 300 kg
// dry mass (test only). Name "B": the 6DOF uses the decision-0006 values of B.
fts::d3::VehicleSpec test_rocket(double payload);

using MetricMap = std::map<std::string, double>;
// Plans and (if s.sixdof) flies one ascent; metrics with keys p_* (planner) and f_* (6DOF).
// events (optional) receives printable lines.
MetricMap run_mission(const Mission& m, const RunSettings& s, std::vector<std::string>* report = nullptr);

}  // namespace fts::d4
