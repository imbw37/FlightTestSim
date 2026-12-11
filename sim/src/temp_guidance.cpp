#include "fts/sim/temp_guidance.hpp"

#include <algorithm>
#include <cmath>

#include "fts/constants.hpp"

namespace fts::sim {

namespace {
constexpr double kMu = c::GM_EARTH;
constexpr double kEquatorialRadius = 6378137.0;  // m (target radii, Global Constraints)
constexpr double kMaxSinPitch = 0.7;             // circularisation pitch limit (about 44 deg)
constexpr double kHoldTime = 4.0;                // s of predicted burn time: freeze the direction
constexpr double kIgniteFraction = 0.5;          // re-ignite at t_apogee - 0.5 * burn time
constexpr double kFallBackAltitude = 100e3;      // m above the equatorial radius, while falling
constexpr double kRadiusControlTime = 30.0;      // s: below this time-to-go only v_r is nulled

bool finite(const Vec3& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

// Local frames and two-body quantities of a state.
struct Kinematics {
  double r = 0;      // radius [m]
  Vec3 r_hat;        // radial unit vector
  Vec3 t_hat;        // horizontal unit vector in the orbit plane, direction of motion
  Vec3 n_hat;        // orbit normal r x v
  Vec3 north, east;  // local horizontal unit vectors (ECI, geocentric)
  double lat = 0;    // geocentric latitude [rad]
  double v_r = 0;    // radial velocity [m/s]
  double v_h = 0;    // horizontal velocity [m/s]
  double a = 0;      // semi-major axis [m] (bound orbits)
  double e = 0;      // eccentricity
  bool bound = false;
  double r_apo = 0;  // apogee radius [m] (bound), +inf when unbound
};

Kinematics kinematics(const Vec3& r, const Vec3& v) {
  Kinematics k;
  k.r = norm(r);
  k.r_hat = r / k.r;
  const Vec3 h = cross(r, v);
  k.n_hat = normalized(h);
  k.t_hat = normalized(cross(h, r));
  k.lat = std::asin(std::clamp(k.r_hat.z, -1.0, 1.0));
  const Vec3 east = cross(Vec3{0, 0, 1}, k.r_hat);
  k.east = norm(east) > 1e-12 ? normalized(east) : k.t_hat;  // at a pole: any horizontal direction
  k.north = cross(k.r_hat, k.east);
  k.v_r = dot(v, k.r_hat);
  k.v_h = dot(v, k.t_hat);
  const double energy = 0.5 * dot(v, v) - kMu / k.r;
  k.bound = energy < 0;
  if (k.bound) {
    k.a = -kMu / (2 * energy);
    k.e = std::sqrt(std::max(0.0, 1.0 - dot(h, h) / (kMu * k.a)));
    k.r_apo = k.a * (1 + k.e);
  } else {
    k.r_apo = HUGE_VAL;
  }
  return k;
}

// Two-body time from the state to the next apogee [s]; 0 for a (nearly) circular orbit.
double time_to_apogee(const Kinematics& k, const Vec3& r, const Vec3& v) {
  if (!k.bound || k.e < 1e-9) return 0.0;
  const double cos_e = std::clamp((1.0 - k.r / k.a) / k.e, -1.0, 1.0);
  const double sin_e = dot(r, v) / (k.e * std::sqrt(kMu * k.a));
  double ecc_anomaly = std::atan2(sin_e, cos_e);
  double m = ecc_anomaly - k.e * std::sin(ecc_anomaly);
  if (m < 0) m += 2 * c::PI;  // [0, 2 pi)
  const double n = std::sqrt(kMu / (k.a * k.a * k.a));
  return (m <= c::PI ? c::PI - m : 3 * c::PI - m) / n;
}

}  // namespace

double target_azimuth(double lat, double incl, bool ascending) {
  const double s = std::cos(incl) / std::cos(lat);
  if (!(std::fabs(s) <= 1.0 + 1e-12)) return s > 0 ? c::PI / 2 : -c::PI / 2;  // no solution: due east / west
  const double az = std::asin(std::clamp(s, -1.0, 1.0));
  return ascending ? az : c::PI - az;
}

namespace {

class TempGuidance {
 public:
  TempGuidance(const MissionInputs& in, const d3::VehicleSpec& v) {
    circular_ = in.kind == TargetKind::Circular;
    r_target_ = kEquatorialRadius + (circular_ ? in.alt_km : in.apogee_km) * 1e3;
    incl_ = in.incl_deg * c::DEG;
    const d3::StageSpec& st = v.stages.back();
    thrust_ = st.thrust_vac;
    ve_ = st.isp_vac * c::G0;
    mdot_ = thrust_ / ve_;
  }

  d3::UpperStageDecision operator()(const d3::UpperStageInputs& s) {
    d3::UpperStageDecision d;
    if (phase_ == Phase::Done || (!s.engine_on && !(s.prop_left > 0))) return finish();
    const Kinematics k = kinematics(s.r, s.v);
    // Falling back below 100 km: the ascent has failed (d3 has no ground contact). End the
    // flight; the orbit run then treats it as a reentry.
    if (k.v_r < 0 && k.r < kEquatorialRadius + kFallBackAltitude) return finish();
    if (phase_ == Phase::FirstBurn) {
      if (k.r_apo < r_target_) {
        d.engine_on = true;
        // The velocity's flight-path angle; horizontal component along the velocity-to-gain
        // towards the target-inclination azimuth (turns the plane while the speed is low).
        steer(d, first_burn_direction(s, k));
        return d;
      }
      if (!circular_) return finish();
      phase_ = Phase::Coast;
    }
    if (phase_ == Phase::Coast) {
      if (!k.bound) return finish();
      if (!ignite_now(s, k)) {
        d.engine_on = false;
        steer(d, k.t_hat);
        return d;
      }
      phase_ = Phase::Circularize;
    }
    // Circularisation burn.
    if (k.bound && k.a >= r_target_) return finish();
    d.engine_on = true;
    steer(d, circularization_direction(s, k));
    return d;
  }

 private:
  enum class Phase { FirstBurn, Coast, Circularize, Done };

  d3::UpperStageDecision finish() {
    phase_ = Phase::Done;
    d3::UpperStageDecision d;
    d.engine_on = false;
    d.finished = true;
    return d;
  }

  static void steer(d3::UpperStageDecision& d, const Vec3& dir) {
    if (!finite(dir) || !(norm(dir) > 0)) return;  // keep the D3 command
    d.steer = true;
    d.thrust_dir_eci = dir;
  }

  // Burn time for dv from mass m (rocket equation, vacuum thrust) [s].
  double burn_time(double m, double dv) const {
    return dv > 0 ? m * (1.0 - std::exp(-dv / ve_)) / mdot_ : 0.0;
  }

  bool ignite_now(const d3::UpperStageInputs& s, const Kinematics& k) const {
    if (k.v_r < 0) return true;  // past apogee
    const double v_apo = std::sqrt(kMu * (2.0 / k.r_apo - 1.0 / k.a));
    const double dv = std::sqrt(kMu / k.r_apo) - v_apo;
    return time_to_apogee(k, s.r, s.v) <= kIgniteFraction * burn_time(s.mass, dv);
  }

  // Horizontal velocity-to-gain: speed v_target along the target-inclination azimuth at the
  // current latitude, minus the current horizontal velocity. Branch: the current motion
  // (north- or southward), which continues the launch azimuth's (northward) branch until the
  // vehicle passes the northernmost point of its plane.
  Vec3 horizontal_to_gain(const d3::UpperStageInputs& s, const Kinematics& k, double v_target) const {
    return v_target * aim_direction(s, k) - (s.v - k.v_r * k.r_hat);
  }

  Vec3 aim_direction(const d3::UpperStageInputs& s, const Kinematics& k) const {
    const double az = target_azimuth(k.lat, incl_, dot(s.v, k.north) >= 0);
    return std::cos(az) * k.north + std::sin(az) * k.east;
  }

  // First (apogee-raising) burn: the velocity's flight-path angle; horizontal component along
  // the velocity-to-gain to the speed, at the current radius, of the ellipse from here to the
  // cutoff apogee r_t (circular) or r_a (elliptical), along the target azimuth.
  Vec3 first_burn_direction(const d3::UpperStageInputs& s, const Kinematics& k) const {
    const double v_target = k.r < r_target_ ? std::sqrt(kMu * (2.0 / k.r - 2.0 / (k.r + r_target_))) : 0.0;
    Vec3 go = horizontal_to_gain(s, k, v_target);
    const Vec3 aim = aim_direction(s, k);
    if (!(dot(go, aim) > 0)) go = aim;  // never thrust backwards
    const double sin_g = k.v_r / norm(s.v);
    return std::sqrt(std::max(0.0, 1.0 - sin_g * sin_g)) * normalized(go) + sin_g * k.r_hat;
  }

  // Circularisation thrust direction: the horizontal velocity-to-gain direction (which also
  // finishes turning the plane to the target inclination), pitched so that the radial
  // acceleration A0 + A1 tau (tau in [0, T], T = predicted time to go) brings the radius to
  // r_t with zero radial velocity at burnout:
  //   v_r + A0 T + A1 T^2 / 2 = 0,   r + v_r T + A0 T^2 / 2 + A1 T^3 / 6 = r_t.
  // Below T = 30 s only v_r is nulled (A1 = 0, A0 = -v_r / T): the cubic profile then asks
  // for accelerations the 2 deg/s attitude rate cannot follow, for a radius error of metres.
  // The thrust supplies A0 minus the gravity-minus-centrifugal acceleration.
  Vec3 circularization_direction(const d3::UpperStageInputs& s, const Kinematics& k) {
    const double v_target = std::sqrt(kMu / r_target_);
    const Vec3 go = horizontal_to_gain(s, k, v_target);
    const double go_h = norm(go);
    const double dv_go = std::hypot(go_h, k.v_r);
    const double t_go = burn_time(s.mass, dv_go);
    if (t_go < kHoldTime && has_hold_) {
      // Freeze the direction in the local frame (the frame turns with the orbit).
      return hold_t_ * k.t_hat + hold_n_ * k.n_hat + hold_r_ * k.r_hat;
    }
    const Vec3 h_dir = go_h > 1e-9 ? go / go_h : k.t_hat;
    const double d1 = -k.v_r;
    const double d2 = r_target_ - k.r - k.v_r * t_go;
    double a1 = 0.0, a0 = d1 / t_go;
    if (t_go >= kRadiusControlTime) {
      a1 = (6.0 * d1 * t_go - 12.0 * d2) / (t_go * t_go * t_go);
      a0 = d1 / t_go - 0.5 * a1 * t_go;
    }
    const double g_net = -kMu / (k.r * k.r) + k.v_h * k.v_h / k.r;
    const double a_thrust = thrust_ / s.mass;
    double sin_p = (a0 - g_net) / a_thrust;
    // A dive beyond the pitch limit (the vehicle a few km above r_t in a short burn, e.g. after
    // the apogee drifted in a long coast) would build a radial rate that the a >= r_t cutoff
    // leaves in the orbit: then only the radial rate is nulled and the radius error is kept.
    // Upward demands stay clamped (pushing up at the limit is the best answer to sinking).
    if (sin_p < -kMaxSinPitch) {
      a0 = d1 / t_go;
      sin_p = (a0 - g_net) / a_thrust;
    }
    if (!std::isfinite(sin_p)) sin_p = 0.0;
    sin_p = std::clamp(sin_p, -kMaxSinPitch, kMaxSinPitch);
    const Vec3 u = std::sqrt(1.0 - sin_p * sin_p) * h_dir + sin_p * k.r_hat;
    hold_t_ = dot(u, k.t_hat);
    hold_n_ = dot(u, k.n_hat);
    hold_r_ = dot(u, k.r_hat);
    has_hold_ = true;
    return u;
  }

  bool circular_ = true;
  double r_target_ = 0;
  double incl_ = 0;  // target inclination [rad]
  double thrust_ = 0, ve_ = 0, mdot_ = 0;
  Phase phase_ = Phase::FirstBurn;
  bool has_hold_ = false;
  double hold_t_ = 1, hold_n_ = 0, hold_r_ = 0;  // frozen direction in (t_hat, n_hat, r_hat)
};
}  // namespace

d3::UpperStageGuidance make_temp_guidance(const MissionInputs& in, const d3::VehicleSpec& v) {
  return TempGuidance(in, v);
}

}  // namespace fts::sim
