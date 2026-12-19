#pragma once
// Baseline ascent settings (SPEC 9.0, decision 0007) and the configurations built
// from them: the 3DOF planner's PlanConfig and the 6DOF guided flight's FlightConfig. The
// experiment (missions.cpp) and the product (sim/src/ascent.cpp) both call these functions, so
// the product flies exactly the experiment's configuration.
#include <vector>

#include "decided_config.hpp"
#include "flight.hpp"
#include "guided_flight.hpp"
#include "planner.hpp"

namespace fts::d4 {

// The two calculation-time settings of SPEC 9.0 stage S, as the product uses them: stage S of
// the D4 experiment chose these and decision 0007 (2.7) confirmed them. The experiment's own
// default (AscentSettings below, h_plan 0.01 s, h_coast 1 ms, decision 0006 as first decided)
// stays the reference of its runs. The product's configuration is flown by
//   d4_guidance --run M --set hplan=0.05 --set hcoast=0.05 --set keepig=1 [--set d3.wn_min=2.5]
// (the last setting for rocket A only: decision 0007 section 2.10).
inline constexpr double kProductPlanStep = 0.05;    // h_plan: planner RK4 step [s]
inline constexpr double kProductCoastFrame = 0.05;  // h_coast: guided-coast frame of the 6DOF [s]
// Coast attitude of the product (GuidanceConfig::coast_align): the nose follows the inertial
// velocity during the coast and takes the second burn's direction this long before the
// predicted re-ignition [s].
inline constexpr double kProductCoastAlign = 60.0;

// The settings of one ascent that the experiment varies; the defaults are the experiment's
// baseline (SPEC 9.0: q_PEG 1 kPa, T_g 1 s, N_it 10, gravity prediction K, T_freeze 5 s, fairing time
// not known, H1 200 km, H_dir 250 km, PEG from stage-2 ignition, 1 ms 6DOF step).
struct AscentSettings {
  // planner
  double h_plan = 0.01;
  bool south = false;  // launch-direction solution (SPEC 3.4)
  SearchSettings search;
  // guidance
  double q_peg = 1000.0, t_g = 1.0, t_freeze = 5.0, h1 = 200e3, h_dir = 250e3;
  int n_it = 10;
  int gravity = 0;  // 0 K, 1 N
  bool fairing_known = false;
  int peg_start_stage = 2;  // 1-based stage whose ignition starts the PEG
  // 6DOF
  double dt = 1e-3;                       // integration and control step [s]
  double h_coast = 1e-3;                  // guided-coast frame [s]
  double log_dt = -1;                     // time-history rows [s]; <= 0: none
  // Decision 0007's amendments of decision 0006 (d3::apply_amendment_0007): off in the
  // experiment's baseline, on in the product.
  bool amendment_0007 = false;
  // GuidanceConfig::coast_align [s]; < 0: the second burn's direction all through the coast
  double coast_align = -1;
};

// The product's settings (decision 0007): the baseline above with the stage-S calculation-time
// settings and the amended control rules.
AscentSettings product_settings();

// Vehicle of an example rocket ("A" or "B") with the decision-0006 values and a payload [kg].
fts::d3::VehicleSpec example_vehicle(const std::string& rocket, double payload_kg);

// Planner configuration for the vehicle (payload set) and the target.
PlanConfig baseline_plan_config(const fts::d3::VehicleSpec& v, const Target& target, const AscentSettings& s);

// 6DOF configuration of the guided flight after the plan pr: the decision-0006 base
// configuration (with decision 0007's amendments when s.amendment_0007), no restart test, no
// time limit, the plan's launch azimuth, the settings' step and log interval. Disturbances off.
fts::d3::FlightConfig baseline_flight_config(const fts::d3::VehicleSpec& v, const PlanResult& pr,
                                             const AscentSettings& s);

// Guidance configuration of the 6DOF flight: the plan's, with the transfer-apogee bias and the
// planned fairing time of pr.
GuidanceConfig flight_guidance_config(const PlanConfig& pc, const PlanResult& pr);

// Connects the guidance to the flight (before its first frame) and sets the command's phase
// times (end of the vertical rise, end of the hold) from the plan.
void connect_guidance(fts::d3::Flight& fl, GuidedFlight& gf, const PlanResult& pr);

}  // namespace fts::d4
