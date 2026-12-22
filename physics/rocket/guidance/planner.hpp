#pragma once
// 3DOF pre-launch planner (SPEC 3): point mass, the same gravity and atmosphere as the 6DOF
// (through an Environment), axial force CA0 at zero angle of attack (decision 0005, engine on
// and off) until the fairing separates, no normal force (S2), the same engine equation and the
// same mass and event rules. The thrust direction is the applied command after the D3 command
// smoothing (AttitudeFollower, decision 0006 2.5). Fixed-step RK4 of h_plan; events (end of the
// vertical rise, end of the hold, fairing, burnout, the cutoff condition, PEG call times) are
// located inside the step; coasts after a cutoff are propagated with DOP853 (by the guidance).
// The planner uses the shared Guidance for the PEG, the cutoff and the re-ignition.
//
// plan_mission() is the pre-launch planning: launch direction from the formula (SPEC 3.4),
// theta_k search (SPEC 3.5), transfer-apogee bias (SPEC 6.2), attitude-program table (SPEC 4.1).
#include <atomic>
#include <functional>
#include <limits>
#include <string>
#include <vector>

#include "command.hpp"
#include "guidance.hpp"

namespace fts::d4 {

struct PlanConfig {
  fts::d3::VehicleSpec vehicle;  // payload set
  GuidanceConfig guidance;
  double theta_k = 0;            // [rad]
  double psi = std::numeric_limits<double>::quiet_NaN();  // Earth-fixed azimuth [rad]; NaN = formula
  bool south = false;            // launch-direction solution
  double vertical_speed = 40.0;  // [m/s]
  double kick_rate = 1.0 * 3.14159265358979323846 / 180.0;  // [rad/s]
  fts::d3::FollowerParams follow;
  bool instant_steering = false; // tests: thrust = raw target (no smoothing)
  double h_plan = 0.02;          // [s]
  double fairing_heating = 1135.0;  // W/m^2
  double t_max = 20000;
  double table_dt = 0.1;
  bool record_table = true;
  bool continue_after_depletion = true;  // S3: the last stage burns on (negative propellant)
  // Validation (experiments/validation): record the state at the start and at the end of every
  // step in PlanFlight::states. Off: nothing is recorded and the flight is unchanged.
  bool record_states = false;
};

// Optional start from a given state (verification tests V3, V4): PEG from the first step.
struct PlanStart {
  double t = 0;
  Vec3 r, v;
  PropArray prop{};
  int stage = 0;
  bool fairing = false;
};

struct Losses {  // from lift-off to the first cutoff, Earth-fixed (air-relative speed) [m/s]
  double ideal = 0, pressure = 0, drag = 0, gravity = 0, steering = 0;
};

struct StateSample {  // PlanConfig::record_states
  double t;
  Vec3 r, v;    // ECI [m], [m/s]
  double mass;  // [kg]
  int stage;    // 0-based stage in use (after its separation: the next one)
};

struct TableSample {
  double t;
  Vec3 u;  // applied command direction (body x), ECI
};

struct PlanFlight {
  bool ok = false;               // reached the final cutoff without a failure
  std::string fail;              // reason if not
  // objective J [가정, rule after the phase-1b review]: propellant left in the stage the guidance
  // cut (first cutoff) + in the stages after it [kg] (may be < 0); without a reduction the last
  // stage's remainder
  double remaining = 0;
  double remaining_last = 0;     // propellant of the last stage at the end [kg]
  double theta_k = 0, psi = 0, sigma_i = 0;
  // events
  double t_vertical = -1, t_kick_end = -1, t_hold_end = -1, t_sep1 = -1, t_ign2 = -1, t_fairing = -1;
  double t_sep2 = -1, t_ign3 = -1, t_cut1 = -1, t_ig = -1, t_cut2 = -1, t_end = 0;
  double q_max = 0, t_q_max = 0, q_ign2 = 0, alt_fairing = 0;
  Vec3 r_sep1, v_sep1;
  double alt_sep1 = 0;
  Vec3 r_cut1, v_cut1, r_end, v_end;
  double mass_end = 0, mass_check = 0;  // V8: mass at the end vs initial - burned - dropped
  double f_resid1 = 0, f_resid2 = 0;    // |f - target| at the cutoffs [m]
  double max_rate_cmd = 0;              // largest applied-command rate after the PEG start [rad/s]
  double ang_prog_peg = 0;              // angle between the last program direction and the first PEG direction
  Losses losses;
  GuidanceStats gs;
  std::vector<TableSample> table;
  std::vector<StateSample> states;  // PlanConfig::record_states
  int steps = 0;
  double cpu = 0;
};

PlanFlight fly_plan(const PlanConfig& c, const Environment& env, const PlanStart* start = nullptr);

// Launch direction of the formula for this configuration (SPEC 3.4).
struct LaunchInfo {
  double phi_c = 0, r_site = 0, v_t = 0, sigma_i = 0, psi = 0;
};
LaunchInfo launch_info(const PlanConfig& c, const Environment& env);

struct SearchPoint {
  double theta_deg, remaining;
  bool ok;
  std::string fail;
};
struct PlanResult {
  bool ok = false;
  std::string fail;
  PlanFlight best;              // final planner flight (with the apogee bias)
  double theta_k = 0, psi = 0, apogee_bias = 0;
  std::vector<SearchPoint> scan, search;
  std::vector<double> bias_steps;  // radius error at the last cutoff per bias iteration [m]
  int flights = 0;
  double cpu = 0;
  bool cancelled = false;  // stopped by the cancel flag (ok false, fail "cancelled")
};
struct SearchSettings {
  double scan_lo_deg = 0.5, scan_hi_deg = 6.0, scan_step_deg = 0.5;
  // adaptive scan (coordinator rule for the computing time): start on [start_lo, start_hi] of the
  // grid above; while the best valid point is at an edge of the evaluated window (or none is
  // valid), extend that side by one grid step up to scan_lo / scan_hi; then Brent as before
  bool adaptive = true;
  double start_lo_deg = 1.5, start_hi_deg = 3.5;
  double tol_deg = 0.002;   // Brent stop [가정, provisional until stage P]
  int bias_iterations = 2;  // SPEC 6.2 (S10)
};
// Optional (the product's progress screen): progress is called with the number of planner
// flights finished after each one; cancel is read before each planner flight and, when set,
// ends the planning with cancelled = true. Without them the planning is unchanged.
using PlanProgress = std::function<void(int flights_done)>;
PlanResult plan_mission(const PlanConfig& c, const Environment& env, const SearchSettings& s = {},
                        const PlanProgress& progress = {}, const std::atomic<bool>* cancel = nullptr);

}  // namespace fts::d4
