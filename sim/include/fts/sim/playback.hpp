#pragma once
// Playback logic of the 3D playback screen (plan Task 7), kept out of app/ so that it is tested
// without a window: the time line of a result, the playback clock, the time bar's scale and
// marks, the lookup of a time in the 10 Hz ascent samples and in up to ~1.05 M orbit snapshots
// (20 years every 600 s), and the two-body state between snapshots. Pure functions of the
// result (no physics models): the screen thread may call them every frame.
//
// Times are world times [s] since lift-off, the time axis of MissionResult.
#include <cstddef>
#include <string>
#include <vector>

#include "fts/sim/mission.hpp"

namespace fts::sim {

// Lift-off, separation (the end of the ascent samples) and the end of the result (the orbit
// run's end: the duration, a reentry or a cancel). t_launch <= t_sep <= t_end.
struct Timeline {
  double t_launch = 0, t_sep = 0, t_end = 0;
};
Timeline make_timeline(const MissionResult& r);

enum class Phase { Ascent, Orbit };
// Orbit from the separation on when the result has an orbit part (t_end > t_sep); a flight
// whose orbit run ended at once stays in the ascent.
Phase phase_at(const Timeline& tl, double t);

// Playback time: advances with the wall clock at the current phase's speed, ascent x1 / x10 /
// x100 (world seconds per second), orbit 1 / 10 / 100 days per second. A tick that crosses
// the separation goes on at the orbit speed; the clock stops at t_end and pauses.
class PlaybackClock {
 public:
  PlaybackClock() = default;
  explicit PlaybackClock(const Timeline& tl) : tl_(tl), t_(tl.t_launch) {}

  void set_speed_ascent(double x);              // > 0, otherwise ignored
  void set_speed_orbit_days_per_s(double d);    // > 0, otherwise ignored
  double speed_ascent() const { return ascent_x_; }
  double speed_orbit_days_per_s() const { return orbit_days_; }

  void tick(double wall_dt);  // wall_dt [s]; nothing while paused
  double t() const { return t_; }
  void seek(double t);        // clamped to [t_launch, t_end]; a non-finite t is ignored
  bool at_end() const { return t_ >= tl_.t_end; }
  const Timeline& timeline() const { return tl_; }

  bool paused = true;

 private:
  Timeline tl_;
  double t_ = 0;
  double ascent_x_ = 10, orbit_days_ = 1;
};

// The time bar: the ascent [t_launch, t_sep] fills the first kAscentBarShare of the bar and
// the orbit part [t_sep, t_end] the rest, each linearly (their time scales differ by up to
// 10^6). Without an orbit part the ascent fills the whole bar. All in double: a pixel of a
// 20-year bar is still resolved to well below a second.
inline constexpr double kAscentBarShare = 0.2;
double bar_fraction(const Timeline& tl, double t);     // [0, 1], t clamped
double bar_time(const Timeline& tl, double fraction);  // the inverse, fraction clamped to [0, 1]

// Marks on the time bar: stage separations ("N단 정지·분리"), the payload separation ("위성
// 분리") or the end of a flight whose guidance did not reach the target ("비행 종료(목표 미달)"), and the
// reentry ("재진입"), from MissionResult::events (labels in mission.hpp), in time order.
enum class MarkKind { StageSeparation, PayloadSeparation, FlightEnd, Reentry };
struct TimeMark {
  double t = 0;
  MarkKind kind = MarkKind::StageSeparation;
  std::string label_ko;
};
std::vector<TimeMark> time_marks(const MissionResult& r);

// Index of the last element whose time is <= t, by binary search; 0 when t is before the first
// element or the vector is empty. Times must be non-decreasing.
std::size_t find_index(const std::vector<double>& times, double t);
std::size_t find_index(const std::vector<Snapshot>& snapshots, double t);
std::size_t find_index(const std::vector<AscentSample>& samples, double t);
// The same over the daily means: the last one whose DailyMean::day is <= day.
std::size_t find_index(const std::vector<DailyMean>& daily, int day);

// The vehicle between the 10 Hz ascent samples: position and velocity from the cubic Hermite
// curve through r, v of the two neighbouring samples, the attitude normalised-linearly
// interpolated, the stage of the earlier sample and its propellant linearly interpolated
// within that stage. Clamped to the first and the last sample; a default pose when there are
// no samples.
struct AscentPose {
  Vec3 r, v;           // ECI [m], [m/s]
  d3::Quat q;          // body -> ECI, body x along the axis towards the nose
  int stage = 0;       // bottom stage, 0 = stage 1
  double prop_kg = 0;  // propellant left in the bottom stage
};
AscentPose ascent_pose_at(const std::vector<AscentSample>& samples, double t);

// Two-body propagation with universal variables: the state dt [s] after s, either direction of
// time. An elliptic orbit is first reduced to within half a period of s. The screen uses it
// only between orbit snapshots (|dt| up to the 600 s snapshot step, orbit_state_at); the tests
// cover ellipses over that range and a hyperbola over +-2,000 s, not long intervals.
State6 kepler_propagate(const State6& s, double dt, double gm);

// Orbit state at t for the screen (design 8.3): kepler_propagate from the last snapshot at or
// before t; the snapshot itself at its own time. t is clamped to [first snapshot,
// max(end_time, last snapshot)], so a run that ended at once (one snapshot) gives that
// snapshot at every t. State6{} without snapshots.
State6 orbit_state_at(const OrbitResult& o, double t);

// MissionResult::sun_dir linearly interpolated at t and normalised, clamped to its first and
// last entries; +x when there are none.
Vec3 sun_dir_at(const MissionResult& r, double t);
// Earth rotation angle at t [rad]: theta0 + OMEGA_EARTH t (the ECI -> Earth-fixed turn).
double earth_angle(const MissionResult& r, double t);

}  // namespace fts::sim
