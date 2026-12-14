#pragma once
// Mission runner of the demo prototype (design 6): input check -> 6DOF ascent (d3::Flight
// with the provisional control values and the temporary guidance) -> payload separation ->
// run_orbit (plan-1 models). Everything is computed on the calling (worker) thread; the
// result also carries what the screen needs so that it never calls a physics function
// (sun directions, Earth rotation angle at launch).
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

#include "d3_math.hpp"  // d3::Quat
#include "fts/orbit_mission.hpp"
#include "fts/sim/mission_types.hpp"

namespace fts::sim {

// One ascent playback sample (10 Hz from the d3 log, plus a last sample at separation).
struct AscentSample {
  double t = 0;   // [s] since lift-off
  Vec3 r, v;      // ECI position of the CG [m], inertial velocity [m/s]
  d3::Quat q;     // attitude, body -> ECI
  float alt_km = 0;      // geodetic altitude
  float speed = 0;       // inertial speed |v| [m/s]
  float mach = 0;        // air-relative
  float q_kpa = 0;       // dynamic pressure
  float accel_g = 0;     // thrust acceleration thrust / mass / g0 (aerodynamic forces excluded)
  float alpha_deg = 0;   // total angle of attack
  float gimbal_deg = 0;  // total gimbal deflection hypot(pitch, yaw)
  float prop_kg = 0;     // propellant left in the current (bottom) stage
  int stage = 0;         // current bottom stage, 0 = stage 1 (after separation: the next stage)
};

struct MissionEvent {
  double t = 0;  // [s] since lift-off
  // 이륙, 최대 동압, N단 정지·분리, 페어링 분리, N단 점화, 엔진 정지, 엔진 정지 (연료 소진),
  // 관성 비행, 재점화, 위성 분리, 비행 종료(궤도 미달), 재진입. The end of the flight is
  // "위성 분리" when the orbit is reached (InsertionSummary::reached_orbit) and
  // "비행 종료(궤도 미달)" otherwise.
  std::string label_ko;
};

// Two-body elements of the separation state (rv_to_elements, GM_EARTH); altitudes from the
// equatorial radius 6,378,137 m.
struct InsertionSummary {
  bool reached_orbit = false;  // bound orbit with perigee altitude >= 120 km
  // Demonstration flag, not an acceptance criterion: circular target, perigee and apogee
  // within +-50 km of the target altitude; elliptical target, apogee within +-100 km.
  bool target_met = false;
  double perigee_km = 0, apogee_km = 0, incl_deg = 0, a_km = 0, e = 0;  // unbound: apogee +inf, a < 0
  double sep_time = 0;  // [s] since lift-off
};

struct MissionResult {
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
  double ascent_cpu_s = 0, orbit_cpu_s = 0;  // wall-clock seconds on the worker thread
};

// Written by run_mission, read by the screen thread.
//   stage: 0 waiting, 1 ascent, 2 orbit, 3 done (also after an error or a cancel)
//   fraction: of the current stage, [0, 1]. Ascent: flight time / (sum of the stages' burn
//     times prop / mdot + (stages - 1) x 2 s stage coast + 200 s coast allowance for a
//     circular target), clamped; set to 1 when the ascent ends. Orbit: run_orbit's progress.
//   sim_time: world time [s] (flight time during the ascent).
//   mean_alt_km: orbit stage only. Geodetic altitude (above the WGS-84 ellipsoid, not from the
//     equatorial radius): the separation state's at the start, then the mean altitude of each
//     completed daily mean (run_orbit's on_day).
//   f107: ascent, the solar cycle's F10.7 at sim_time; orbit, F10.7 at the separation, then
//     the daily mean's F10.7.
//   ascent_end_time: world time [s] of the ascent's final state (the separation), set before
//     stage becomes 2; 0 until then (sim_time lags the ascent by up to 1 s of flight).
struct MissionProgress {
  std::atomic<int> stage{0};
  std::atomic<double> fraction{0}, sim_time{0}, mean_alt_km{0}, f107{0}, ascent_end_time{0};
};

// Checks that keep the computation well defined: finite values, payload > 0, |latitude| < 90,
// the inclination reachable from the latitude (|lat| <= i <= 180 - |lat|), a valid date, local
// solar time in [0, 24), target altitudes > 0 (apogee >= perigee), satellite values >= 0,
// solar values and orbit days. Empty: valid; otherwise the first problem in Korean.
// run_mission applies it; validate_inputs (ranges.hpp) adds the temporary guidance's ranges.
std::string check_mission_inputs(const MissionInputs& in);

// Never throws. data_dir is the folder that holds gravity/EGM2008_120.gfc; it stays a
// std::filesystem::path to the file stream (Hangul folders on Windows). Invalid inputs,
// missing data or an exception inside the computation fill error_ko (Korean) and return.
// An ascent that does not reach orbit still returns a playable result: the orbit run starts
// from the final ascent state and ends at once or at reentry ("재진입"). The final state is
// the payload separation (the temporary guidance always finishes, also when the vehicle
// falls back below 100 km), or ground contact before the last stage burns (checked every
// 1,000 frames after 10 s of flight). Either is labelled "비행 종료(궤도 미달)".
// The ascent is stepped here (Flight::step_frame) rather than with Flight::run() so that the
// cancel flag and the progress are handled every 1,000 control frames (1 s of flight).
MissionResult run_mission(const MissionInputs& in, const std::filesystem::path& data_dir,
                          MissionProgress& progress, const std::atomic<bool>& cancel);

}  // namespace fts::sim
