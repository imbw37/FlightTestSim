#include "command.hpp"

#include <algorithm>
#include <cmath>

#include "fts/constants.hpp"

namespace fts::d3 {

const char* phase_name(CmdPhase p) {
  switch (p) {
    case CmdPhase::Vertical: return "vertical";
    case CmdPhase::Kick: return "pitch-over";
    case CmdPhase::Hold: return "hold";
    case CmdPhase::AirRelative: return "air-relative velocity";
    case CmdPhase::Inertial: return "inertial velocity";
    case CmdPhase::Maneuver: return "restart-test maneuver";
  }
  return "?";
}

LaunchAzimuth launch_azimuth(double lat, double inc, double vo, double site_radius) {
  LaunchAzimuth a;
  const double s = std::clamp(std::cos(inc) / std::cos(lat), -1.0, 1.0);
  a.inertial = std::asin(s);
  const double veq = c::OMEGA_EARTH * site_radius * std::cos(lat);
  a.relative = std::atan2(vo * std::sin(a.inertial) - veq, vo * std::cos(a.inertial));
  return a;
}

CommandGenerator::CommandGenerator(const CommandParams& p, const World& world, double az, const Quat& q0)
    : p_(p), q_cmd_(q0), q_hold_(q0) {
  const LocalFrame f = world.site_frame(0.0);
  const Vec3 h0 = std::cos(az) * f.north + std::sin(az) * f.east;
  const double th0 = world.earth_angle(0.0);
  up0_ecef_ = eci_to_ecef(f.up, th0);
  h0_ecef_ = eci_to_ecef(h0, th0);
  y_ref_ = normalized(cross(h0, f.up));
}

Quat CommandGenerator::from_direction(const Vec3& x_in) const {
  const Vec3 x = normalized(x_in);
  const Vec3 y = normalized(y_ref_ - dot(y_ref_, x) * x);
  return from_axes(x, y, cross(x, y));
}

void CommandGenerator::start_maneuver(double t) {
  phase_ = CmdPhase::Maneuver;
  t_man_ = t;
  q_hold_ = q_cmd_;
}

void CommandGenerator::set_external_direction(const Vec3* x_dir_eci) {
  has_ext_ = x_dir_eci != nullptr && norm(*x_dir_eci) > 0;
  if (has_ext_) ext_dir_ = *x_dir_eci;
}

void CommandGenerator::update(const World& world, const CommandInputs& in, double dt) {
  if (!(dt > 0)) return;
  const double th = world.earth_angle(in.t);
  const Vec3 up = ecef_to_eci(up0_ecef_, th), hz = ecef_to_eci(h0_ecef_, th);
  const double vair = norm(in.v_air);
  Quat raw = q_cmd_;
  switch (phase_) {
    case CmdPhase::Vertical:
      raw = from_direction(up);
      if (vair >= p_.vertical_speed) {
        phase_ = CmdPhase::Kick;
        t_kick_ = in.t;
      }
      break;
    case CmdPhase::Kick: {
      const double a = std::min(p_.kick_angle, p_.kick_rate * (in.t - t_kick_));
      raw = from_direction(std::cos(a) * up + std::sin(a) * hz);
      if (a >= p_.kick_angle) phase_ = CmdPhase::Hold;
      break;
    }
    case CmdPhase::Hold: {
      const double a = p_.kick_angle;
      raw = from_direction(std::cos(a) * up + std::sin(a) * hz);
      const double av = std::acos(std::clamp(dot(in.v_air, up) / std::max(vair, 1e-9), -1.0, 1.0));
      if (av >= a) phase_ = CmdPhase::AirRelative;
      break;
    }
    case CmdPhase::AirRelative:
      raw = from_direction(in.v_air);
      if (in.q_inf > p_.q_switch) q_was_high_ = true;
      if (q_was_high_ && in.q_inf < p_.q_switch) phase_ = CmdPhase::Inertial;
      break;
    case CmdPhase::Inertial:
      raw = from_direction(in.v);
      break;
    case CmdPhase::Maneuver:
      raw = in.t >= t_man_ + p_.maneuver_delay
                ? q_hold_ * from_axis_angle({0, 1, 0}, p_.maneuver_angle)
                : q_hold_;
      break;
  }
  if (has_ext_) raw = from_direction(ext_dir_);
  const Vec3 phi = rotation_vector(conj(q_cmd_) * raw);
  const double ang = norm(phi), step = p_.rate_limit * dt;
  Vec3 applied = phi;
  Quat next = raw;
  if (ang > step) {
    applied = phi * (step / ang);
    next = q_cmd_ * from_axis_angle(phi / ang, step);
  }
  w_cmd_ = rotate(q_cmd_, applied) / dt;
  q_cmd_ = normalized(next);
}

}  // namespace fts::d3
