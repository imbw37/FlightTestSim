#pragma once
// The ascent of a mission: pre-launch planning (D4 3DOF planner, theta_k search, launch
// direction, transfer-apogee bias, attitude-program table) and the 6DOF guided flight (D3
// flight + D4 guidance), both with the baseline settings of the D4 experiment
// (experiments/rocket/d4_guidance/baseline.hpp) and the one world of the mission.
//
// THREAD SAFETY: as run_mission (mission.hpp): one ascent at a time per process.
#include <atomic>
#include <functional>
#include <string>
#include <vector>

#include "d3_math.hpp"  // d3::Quat
#include "flight.hpp"   // d3::FlightEvent
#include "fts/sim/mission_types.hpp"
#include "fts/vec3.hpp"
#include "guidance.hpp"  // d4::Target
#include "world.hpp"

namespace fts::sim {

// True when the d3 flight computed the aerodynamic force for the state it logged at time t:
// the vehicle has a fairing and t is before its separation (t_fairing: the time of the
// "fairing separation" event, +infinity while attached). d3::Flight computes the aerodynamic
// force only with the fairing attached (Flight::update_aero_models). A log row is the state
// at a frame start and the separation is made at a frame end, so the row at the event's time
// is already without.
inline bool aero_force_computed(double t, bool has_fairing, double t_fairing) { return has_fairing && t < t_fairing; }

// One ascent playback sample (10 Hz from the d3 log, plus the last sample: the hand-over state).
struct AscentSample {
  double t = 0;   // [s] since lift-off
  Vec3 r, v;      // ECI position of the CG [m], inertial velocity [m/s]
  d3::Quat q;     // attitude, body -> ECI
  float alt_km = 0;      // geodetic altitude
  float speed = 0;       // inertial speed |v| [m/s]
  float mach = 0;        // air-relative
  float q_kpa = 0;       // dynamic pressure
  float accel_g = 0;     // thrust acceleration thrust / mass / g0 (aerodynamic forces excluded)
  // total angle of attack (nose against the velocity relative to the rotating atmosphere);
  // NaN where the flight computes no aerodynamic force, i.e. from the fairing separation on
  // (aero_force_computed): the screen shows a dash, ascent.csv an empty cell
  float alpha_deg = 0;
  float gimbal_deg = 0;  // total gimbal deflection hypot(pitch, yaw)
  float prop_kg = 0;     // propellant left in the current (bottom) stage
  int stage = 0;         // current bottom stage, 0 = stage 1 (after separation: the next stage)
};

// Result of the pre-launch planning.
struct PlanSummary {
  bool ok = false;          // a plan was found (also when it predicts a shortage)
  bool shortage = false;    // predicted remaining propellant < 0 (D4 SPEC 8): flown to depletion
  std::string fail;         // the planner's reason when !ok (English, from the planner)
  double kick_deg = 0;      // kick angle theta_k
  double azimuth_deg = 0;   // Earth-relative launch azimuth (from north, clockwise)
  int flights = 0;          // planner flights
  double seconds = 0;       // wall-clock seconds of the planning
  double remaining_kg = 0;  // predicted remaining propellant (cut stage and the stages above; < 0: short)
  double end_time = 0;      // predicted end of the ascent [s since lift-off]
};

// How the ascent ended. Only the first three give a state for the orbit run.
enum class GuidanceOutcome {
  Reached,             // the guidance finished, no depletion, no guidance failure
  PropellantDepleted,  // the last stage ran out of propellant before the guidance's cutoff
  GuidanceFailed,      // PEG convergence failure, late cutoff, ... (failure_ko)
  GroundContact,       // the flight was stopped below the ground
  NotFinite,           // the flight stopped with a non-finite state
  Cancelled,           // stopped by the cancel flag
  Unfinished,          // ended otherwise without the guidance's final cutoff (not expected)
};
// True when the ascent ended in a state the orbit run can start from.
inline bool has_orbit_state(GuidanceOutcome o) {
  return o == GuidanceOutcome::Reached || o == GuidanceOutcome::PropellantDepleted ||
         o == GuidanceOutcome::GuidanceFailed;
}

struct AscentRun {
  PlanSummary plan;
  bool flown = false;           // the 6DOF flight started (the plan was found)
  bool cancelled = false;       // stopped by the cancel flag (planning or flight)
  bool ground_contact = false;  // the flight was stopped below the ground
  GuidanceOutcome outcome = GuidanceOutcome::Unfinished;
  std::string failure_ko;       // GuidanceFailed: the reasons in Korean
  int n_stages = 0;               // stages of the vehicle
  bool last_stage_ignited = true; // false: the guidance reached the target with a lower stage
  // propellant left after the last cutoff: the cut stage and the stages above it (D3 empties a
  // separated stage) [kg], and the last stage's alone
  double remaining_kg = 0, remaining_last_kg = 0;
  // State at the last engine cutoff (guidance cutoff or depletion; the final state of an
  // unfinished flight): the payload separation and the orbit run's initial state.
  double t_cut = 0;
  Vec3 r_cut, v_cut;
  std::vector<AscentSample> samples;      // 10 Hz, the last one is the cutoff state
  std::vector<d3::FlightEvent> events;    // the flight's events (English, flight.cpp)
  double q_max = 0, t_q_max = 0;          // maximum dynamic pressure [Pa] and its time
  double flight_seconds = 0;              // wall-clock seconds of the 6DOF flight
};

struct AscentCallbacks {
  // after each planner flight: flights finished and the expected number (an estimate)
  std::function<void(int done, int expected)> planning;
  // when the 6DOF flight starts, and every 1,000 control frames: flight time and the plan's
  // predicted end time
  std::function<void(double t, double t_expected)> flying;
};

// The 6DOF flight's disturbances of the inputs (the D4 experiment's d3.* keys: degrees to
// radians as x * pi / 180, gust base altitude km to m); switched-off disturbances are zero.
d3::Disturbances flight_disturbances(const DisturbanceInputs& d);

// Guidance target of the inputs (orbit altitudes, altitude_ref.hpp; inclination).
d4::Target guidance_target(const MissionInputs& in);

// Plans and flies the ascent in `world` (built with world_config(in, ...)). Never returns a
// flight when the plan fails for a reason other than a predicted shortage (plan.ok false).
// cancel (optional) is read before each planner flight and every 1,000 control frames.
// Throws only what the physics code throws (run_mission catches it).
AscentRun run_ascent(const MissionInputs& in, const d3::World& world, const AscentCallbacks& cb,
                     const std::atomic<bool>* cancel);

}  // namespace fts::sim
