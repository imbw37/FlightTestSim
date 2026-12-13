#pragma once
// Commanded attitude for D3 (SPEC 6, replaced by real guidance in D4):
//   1. vertical rise until the air-relative speed reaches 40 m/s [가정]
//   2. pitch-over towards the launch azimuth at a constant rate by theta_k, then hold that
//      Earth-fixed attitude until the air-relative velocity has turned as far
//   3. in the atmosphere: zero angle of attack (air-relative velocity direction), roll 0
//   4. after the dynamic pressure has fallen below 1 kPa: inertial velocity direction
//   + restart test of the last stage: hold, then rotate 90 deg in pitch during the coast.
// The applied command follows this raw target through AttitudeFollower (rate and angular
// acceleration limits, feed-forward of the target's own rate). During the coast between
// stages the applied command is held (SPEC 6).
// Roll 0: body y axis along the projection of y_ref = H0 x U0 (launch site, t = 0, ECI);
// at lift-off x = up, y = H0 x U0, z = H0 (downrange), so the pitch-over is a negative pitch.
#include "d3_math.hpp"
#include "rules.hpp"
#include "world.hpp"

namespace fts::d3 {

// Command smoothing (SPEC 6, 13.2) [가정]: the applied attitude q follows the raw target with
// |w| <= rate_limit and |dw/dt| <= accel_limit (w: ECI angular rate of the applied command).
//   w_des = w_ff + n v(phi),  w_ff = raw target rate (backward difference, clipped to the rate
//   limit; a change faster than jump_factor x rate_limit is a jump and keeps the last w_ff),
//   phi = angle from q to the raw target, n its axis (ECI),
//   v(phi) = sqrt(c^2 + 2 a_b phi) - c, a_b = brake_fraction x accel_limit, c = a_b / gain.
// v is ~gain x phi near 0 and needs at most a_b of deceleration, so a step is closed without
// overshoot and a constant-rate target is followed without steady lag. w moves towards w_des
// by at most accel_limit x dt per update (rate continuous), w_des is clipped to rate_limit.
struct FollowerParams {
  double rate_limit = rules::kCmdRateLimitDps * 3.14159265358979323846 / 180.0;     // [rad/s]
  double accel_limit = rules::kCmdAccelLimitDps2 * 3.14159265358979323846 / 180.0;  // [rad/s^2]
  double gain = 2.0;            // [1/s] [가정]
  double brake_fraction = 0.9;  // [가정]
  double jump_factor = 10.0;    // [가정]
};

class AttitudeFollower {
 public:
  AttitudeFollower() = default;
  AttitudeFollower(const FollowerParams& p, const Quat& q0) : p_(p), q_(q0), raw_prev_(q0) {}
  // Advance by dt towards `raw`. frozen: hold the applied attitude (rate 0); the target rate
  // estimate keeps running.
  void update(const Quat& raw, double dt, bool frozen = false);
  void stop() { w_ = {0, 0, 0}; }  // rate 0 (C1: command held)
  const Quat& q() const { return q_; }
  const Vec3& w() const { return w_; }  // ECI
  const Vec3& feed_forward() const { return w_ff_; }

 private:
  FollowerParams p_;
  Quat q_, raw_prev_;
  Vec3 w_, w_ff_;
  bool have_prev_ = false;
};

struct CommandParams {
  double vertical_speed = 40.0;        // [m/s]
  double kick_angle = 0.0;             // theta_k [rad]
  double kick_rate = 1.0 * 3.14159265358979323846 / 180.0;  // [rad/s]
  double q_switch = 1000.0;            // [Pa]
  FollowerParams follow;
  double maneuver_angle = 90.0 * 3.14159265358979323846 / 180.0;  // restart test, about body y
  double maneuver_delay = 5.0;         // [s] after the first shutdown of the last stage
};

enum class CmdPhase { Vertical, Kick, Hold, AirRelative, Inertial, Maneuver };
const char* phase_name(CmdPhase p);

// Launch direction (SPEC 6): inertial azimuth from sin(b_I) = cos(i) / cos(lat), then the
// Earth-relative azimuth tan(b_R) = (v_o sin b_I - v_eq) / (v_o cos b_I).
struct LaunchAzimuth {
  double inertial = 0, relative = 0;  // [rad] from north towards east
};
LaunchAzimuth launch_azimuth(double lat, double inclination, double orbit_speed, double site_radius);

struct CommandInputs {
  double t = 0;
  Vec3 r, v;        // ECI
  Vec3 v_air;       // air-relative velocity used by the guidance (no gust, SPEC 6), ECI
  double q_inf = 0;
};

class CommandGenerator {
 public:
  CommandGenerator() = default;
  CommandGenerator(const CommandParams& p, const World& world, double azimuth_relative, const Quat& q0);

  // Advance the applied command to time in.t (frame length dt); frozen: stage coast (held).
  void update(const World& world, const CommandInputs& in, double dt, bool frozen = false);
  void start_maneuver(double t);  // last stage shut down: hold, then rotate
  void stop() { follow_.stop(); }  // C1: keep the applied command, zero rate
  // D4 guided flights: advance the applied command towards an externally computed raw target
  // (same smoothing; frozen: stage coast). Not used by the D3 experiment.
  void update_raw(const Quat& raw, double dt, bool frozen = false) {
    if (!(dt > 0)) return;
    raw_ = raw;
    follow_.update(raw, dt, frozen);
  }
  // Raw target attitude with body x along x_in and roll 0 (body y towards y_ref).
  Quat from_direction(const Vec3& x_in) const;
  // D4 guided flights: phase times for the window labels (the guidance runs the program).
  void set_phase_times(double kick, double air) {
    t_kick_ = kick;
    t_air_ = air;
  }
  const Quat& command() const { return follow_.q(); }
  const Vec3& rate() const { return follow_.w(); }  // ECI angular rate of the applied command
  const Quat& raw() const { return raw_; }
  CmdPhase phase() const { return phase_; }
  Vec3 y_ref() const { return y_ref_; }
  double kick_start() const { return t_kick_; }
  double air_relative_start() const { return t_air_; }

 private:
  CommandParams p_;
  Vec3 up0_ecef_, h0_ecef_, y_ref_;
  CmdPhase phase_ = CmdPhase::Vertical;
  double t_kick_ = -1, t_air_ = -1, t_man_ = -1;
  bool q_was_high_ = false;
  Quat q_hold_, raw_;
  AttitudeFollower follow_;
};

}  // namespace fts::d3
