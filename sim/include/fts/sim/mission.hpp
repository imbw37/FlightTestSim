#pragma once
// Mission runner (stage-2 plan section 2): input check -> pre-launch planning (D4 3DOF planner)
// -> 6DOF guided flight (D3 flight + D4 guidance, ascent.hpp) -> payload separation at the
// last engine cutoff -> run_orbit (plan-1 models). One d3::World built from the inputs' date,
// site and solar activity is shared by the planner, the flight and the hand-over. Everything is
// computed on the calling (worker) thread; the result also carries what the screen needs so
// that it never calls a physics function (sun directions, Earth rotation angle at launch).
//
// THREAD SAFETY: NRLMSISE-00 and the d3 aerodynamic-model cache keep static state. Only ONE
// run_mission may run at a time in a process (one worker thread), and no other thread may
// call physics functions while it runs. MissionProgress and the cancel flag are the only
// shared objects.
//
// Time base: all times are world times in seconds since lift-off (the launch epoch of
// make_world_epoch for the inputs' date, local solar time and longitude). The orbit run
// starts at the separation time (OrbitScenario::t0) with the launch epoch.
#include <atomic>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "fts/orbit_mission.hpp"
#include "fts/sim/ascent.hpp"  // AscentSample, PlanSummary, GuidanceOutcome
#include "fts/sim/input_check.hpp"
#include "fts/sim/mission_types.hpp"

namespace fts::sim {

struct MissionEvent {
  double t = 0;  // [s] since lift-off
  // 이륙, 최대 동압, N단 정지·분리, 페어링 분리, N단 점화, 엔진 정지, 엔진 정지 (연료 소진),
  // 관성 비행, 재점화, N단 점화 (둘째 연소), 위성 분리, 비행 종료(목표 미달), 지면 충돌,
  // 계산 중단 (상태값 이상), 재진입. The end of the ascent is "위성 분리" when the guidance reached
  // the target (InsertionSummary::reached_orbit), "지면 충돌" or "계산 중단 (상태값 이상)" when
  // the flight was stopped (no orbit run), and "비행 종료(목표 미달)" otherwise. At the
  // guidance's final cutoff only "엔진 정지" is listed (no coast, depletion or stage line).
  std::string label_ko;
};

// The project's accuracy criteria (D4 SPEC 0.1, 1.3) on the two-body elements at the last cutoff.
inline constexpr double kCriterionAM = 1000.0;  // |a - a*| [m]
inline constexpr double kCriterionE = 0.001;    // |e - e*|
inline constexpr double kCriterionIDeg = 0.01;  // |i - i*| [deg]

// The ascent's outcome and the two-body elements (d4::two_body, mu of decision 0001) of the
// state at the last engine cutoff (the separation); altitudes are orbit altitudes
// (altitude_ref.hpp).
struct InsertionSummary {
  // The guidance finished (its final cutoff), no propellant depletion and no guidance failure
  // (GuidanceOutcome::Reached). Whether the satellite then stays in orbit is shown by the orbit
  // run (reentry event), not by this flag.
  bool reached_orbit = false;
  // The project's criteria on the elements at the last cutoff: |da| <= 1 km, |de| <= 0.001,
  // |di| <= 0.01 deg (D4 SPEC 0.1, 1.3).
  bool target_met = false;
  GuidanceOutcome outcome = GuidanceOutcome::Unfinished;
  std::string failure_ko;  // GuidanceFailed: the reasons
  int n_stages = 0;
  bool last_stage_ignited = true;  // false: a lower stage reached the target (the last never burned)
  double target_a_km = 0, target_e = 0, target_incl_deg = 0;  // a*, e*, i*
  double target_perigee_km = 0, target_apogee_km = 0;          // the inputs' orbit altitudes
  // Elements; NaN when the ascent gave no orbit state (has_orbit_state false).
  double perigee_km = 0, apogee_km = 0, incl_deg = 0, a_km = 0, e = 0;  // unbound: apogee +inf, a < 0
  double da_m = 0, de = 0, di_deg = 0;  // differences from the target (a - a*, e - e*, i - i*)
  bool a_ok = false, e_ok = false, i_ok = false;  // each criterion (kCriterion*)
  double remaining_kg = 0;       // propellant left (cut stage and the stages above)
  double remaining_last_kg = 0;  // propellant left in the last stage
  double sep_time = 0;  // [s] since lift-off
  Vec3 r, v;            // ECI state at the separation (the orbit run's initial state)
};

struct MissionResult {
  MissionMode mode = MissionMode::Launch;  // SatelliteOnly: no plan, no ascent; the orbit from t = 0
  PlanSummary plan;  // pre-launch planning (also when its failure ends the mission: error_ko)
  std::vector<AscentSample> ascent;
  std::vector<MissionEvent> events;  // sorted by time
  InsertionSummary insertion;
  OrbitResult orbit;  // empty when the ascent was cancelled or an error occurred
  // (world time, ECI unit vector to the Sun): every 10 s from 0 to the separation, then every
  // 3,600 s to the end of the orbit run, ending exactly at the last propagated time.
  std::vector<std::pair<double, Vec3>> sun_dir;
  double theta0 = 0;  // Earth rotation angle at t = 0 (the screen turns the Earth by theta0 + Omega t)
  bool cancelled = false;  // stopped by the cancel flag (ascent: no orbit; orbit: partial orbit)
  std::string error_ko;    // non-empty: invalid inputs, missing data or a computation error
  // wall-clock seconds on the worker thread: planning + flight, the flight alone, the orbit run
  double ascent_cpu_s = 0, flight_cpu_s = 0, orbit_cpu_s = 0;
};

// MissionProgress::stage values.
inline constexpr int kStageWaiting = 0;
inline constexpr int kStagePlanning = 1;  // pre-launch planning
inline constexpr int kStageAscent = 2;    // 6DOF guided flight
inline constexpr int kStageOrbit = 3;
inline constexpr int kStageDone = 4;      // also after an error or a cancel

// Written by run_mission, read by the screen thread.
//   stage: kStage* above.
//   fraction: of the current stage, [0, 1]. Planning: planner flights / an estimate of their
//     number, clamped below 1. Ascent: flight time / the plan's predicted end of the ascent,
//     clamped; set to 1 when the ascent ends. Orbit: run_orbit's progress.
//   sim_time: world time [s] (flight time during the ascent; 0 while planning).
//   mean_alt_km: orbit stage only. Geodetic altitude (above the WGS-84 ellipsoid, not from the
//     equatorial radius): the separation state's at the start, then the mean altitude of each
//     completed daily mean (run_orbit's on_day).
//   f107: ascent, the solar cycle's F10.7 at sim_time; orbit, F10.7 at the separation, then
//     the daily mean's F10.7.
//   plan_flights: planner flights finished (planning stage and after).
//   ascent_end_time: world time [s] of the ascent's final state (the separation), set before
//     stage becomes kStageOrbit; 0 until then (sim_time lags the ascent by up to 1 s of flight).
struct MissionProgress {
  std::atomic<int> stage{kStageWaiting};
  std::atomic<int> plan_flights{0};
  std::atomic<double> fraction{0}, sim_time{0}, mean_alt_km{0}, f107{0}, ascent_end_time{0};
};

// Never throws. data_dir is the folder that holds gravity/EGM2008_120.gfc; it stays a
// std::filesystem::path to the file stream (Hangul folders on Windows). Invalid inputs
// (validate_inputs, input_check.hpp), missing data, a failed plan (other than a predicted
// propellant shortage) or an exception inside the computation fill error_ko (Korean) and
// return. A plan that predicts a shortage is still flown (D4 SPEC 8): the last stage burns to
// depletion and the orbit run starts from that state. The orbit run starts from the state at
// the last engine cutoff (or the final state of a flight stopped at ground contact), and ends
// at once or at reentry ("재진입") when that state is below the reentry altitude.
// The cancel flag stops the planning (before each planner flight), the flight (every 1,000
// control frames) or the orbit run: cancelled is set; a cancel before the orbit run gives no
// orbit.
MissionResult run_mission(const MissionInputs& in, const std::filesystem::path& data_dir,
                          MissionProgress& progress, const std::atomic<bool>& cancel);

// Parts of run_mission (exposed for the tests).
std::vector<MissionEvent> mission_events(const AscentRun& a);  // sorted by time, end label included
InsertionSummary insertion_summary(const MissionInputs& in, const AscentRun& a);
// The orbit run's scenario from the ascent's cutoff state, with the epoch of the mission's world.
OrbitScenario orbit_scenario(const MissionInputs& in, const d3::World& world, const AscentRun& a);

}  // namespace fts::sim
