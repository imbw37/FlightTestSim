#pragma once
// Commanded attitude for D3 (SPEC 6, replaced by real guidance in D4):
//   1. vertical rise until the air-relative speed reaches 40 m/s [가정]
//   2. pitch-over towards the launch azimuth at a constant rate by theta_k, then hold that
//      Earth-fixed attitude until the air-relative velocity has turned as far
//   3. in the atmosphere: zero angle of attack (air-relative velocity direction), roll 0
//   4. after the dynamic pressure has fallen below 1 kPa: inertial velocity direction
//   + restart test of the last stage: hold, then rotate 90 deg in pitch during the coast.
// The applied command moves towards the raw target at most 2 deg/s [가정].
// Roll 0: body y axis along the projection of y_ref = H0 x U0 (launch site, t = 0, ECI);
// at lift-off x = up, y = H0 x U0, z = H0 (downrange), so the pitch-over is a negative pitch.
#include "d3_math.hpp"
#include "world.hpp"

namespace fts::d3 {

struct CommandParams {
  double vertical_speed = 40.0;        // [m/s]
  double kick_angle = 0.0;             // theta_k [rad]
  double kick_rate = 1.0 * 3.14159265358979323846 / 180.0;  // [rad/s]
  double q_switch = 1000.0;            // [Pa]
  double rate_limit = 2.0 * 3.14159265358979323846 / 180.0;  // [rad/s]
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
  Vec3 v_air;       // air-relative velocity (incl. gust), ECI
  double q_inf = 0;
};

class CommandGenerator {
 public:
  CommandGenerator() = default;
  CommandGenerator(const CommandParams& p, const World& world, double azimuth_relative, const Quat& q0);

  // Advance the applied command to time in.t (frame length dt). Returns nothing; read
  // command() / rate().
  void update(const World& world, const CommandInputs& in, double dt);
  void start_maneuver(double t);  // last stage shut down: hold, then rotate
  void hold() { w_cmd_ = {0, 0, 0}; }  // keep the applied command, zero rate
  // External steering (upper-stage guidance): while set, the raw target's body x axis is
  // this ECI direction (copied; it need not be a unit vector), with the same roll reference
  // and rate limit; the phase logic keeps running underneath. nullptr clears it.
  void set_external_direction(const Vec3* x_dir_eci);
  const Quat& command() const { return q_cmd_; }
  const Vec3& rate() const { return w_cmd_; }  // ECI angular rate of the applied command
  CmdPhase phase() const { return phase_; }
  Vec3 y_ref() const { return y_ref_; }
  double kick_start() const { return t_kick_; }

 private:
  Quat from_direction(const Vec3& x) const;

  CommandParams p_;
  Vec3 up0_ecef_, h0_ecef_, y_ref_;
  CmdPhase phase_ = CmdPhase::Vertical;
  double t_kick_ = -1, t_man_ = -1;
  bool q_was_high_ = false;
  Quat q_cmd_, q_hold_;
  Vec3 w_cmd_;
  bool has_ext_ = false;
  Vec3 ext_dir_;
};

}  // namespace fts::d3
