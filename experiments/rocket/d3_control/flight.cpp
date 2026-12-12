#include "flight.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <numbers>

#include "fts/constants.hpp"
#include "rules.hpp"

namespace fts::d3 {

namespace {
constexpr double kG0 = 9.80665;
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kFairingHeating = 1135.0;  // W/m^2 (design document)

// Aero models are expensive to build (Taylor-Maccoll nose table): one cache per process.
const DistributedAero* cached_aero(const VehicleSpec& v, const Configuration& c,
                                   const fts::d2::AeroOptions& o) {
  static std::map<std::string, std::unique_ptr<DistributedAero>> cache;
  char key[256];
  std::snprintf(key, sizeof key, "%s|%.6f|%.6f|%d|%d|%d|%.6f|%.6f|%d", v.name.c_str(), v.diameter,
                c.length(v), c.bottom, c.fairing ? 1 : 0, o.crossflow_reynolds_effect ? 1 : 0,
                o.reynolds_fade_start_mn, o.reynolds_fade_end_mn, static_cast<int>(o.crossflow_band));
  auto it = cache.find(key);
  if (it != cache.end()) return it->second.get();
  fts::d2::AeroGeometry g;
  g.diameter = v.diameter;
  g.length = c.length(v);
  g.nose_length = v.fairing_length;
  g.nose_shape = fts::d2::NoseShape::TangentOgive;
  g.nozzle_exit_area = nozzle_exit_area(v, c.bottom);
  auto p = std::make_unique<DistributedAero>(g, o);
  const DistributedAero* raw = p.get();
  cache.emplace(key, std::move(p));
  return raw;
}
}  // namespace

bool FlightMetrics::pass_attitude() const {  // false for NaN
  return max_err_outside <= rules::kMaxAttitudeErrorDeg * kDeg &&
         max_err_window <= rules::kWindowAttitudeErrorDeg * kDeg;
}
bool FlightMetrics::pass_alpha() const { return max_alpha_maxq <= rules::kMaxAlphaDeg * kDeg; }
bool FlightMetrics::pass_saturation() const { return max_sat_episode <= rules::kMaxSaturationS; }

Flight::Flight(const FlightConfig& cfg, const World& world)
    : cfg_(cfg), world_(&world), mass_(cfg.vehicle) {
  const VehicleSpec& v = cfg_.vehicle;
  conf_ = {0, v.fairing_length > 0};
  for (int k = 0; k < v.n_stages(); ++k) y_.prop[k] = v.stages[k].prop_mass;
  const MassProperties mp = mass_.properties(conf_, y_.prop);
  const double h_cg = conf_.length(v) - mp.s_cg;  // nozzle exit on the pad [가정]
  y_.t = 0;
  y_.r = world.site_position(0.0, h_cg);
  y_.v = cross(World::earth_rate(), y_.r);
  az_ = launch_azimuth(world.config().site.lat, v.target_inclination, v.target_speed,
                       norm(world.site_position(0.0, 0.0)));
  const LocalFrame f = world.site_frame(0.0);
  const Vec3 h0 = std::cos(az_.relative) * f.north + std::sin(az_.relative) * f.east;
  const Vec3 x = f.up, yv = normalized(cross(h0, f.up));
  y_.q = from_axes(x, yv, cross(x, yv));
  y_.w = rotate_inv(y_.q, World::earth_rate());
  y_.w.x += cfg_.dist.liftoff_roll_rate;
  cmdgen_ = CommandGenerator(cfg_.cmd, world, az_.relative, y_.q);
  seg_ = Seg::Burn;
  engine_on_ = true;
  prop_end_ = (v.n_stages() == 1 && cfg_.restart_test) ? v.stages[0].prop_mass * (1 - cfg_.restart_fraction) : 0.0;
  update_aero_models();
  rec_.reserve(800000);
  event("lift-off");
}

void Flight::event(const std::string& what) { events_.push_back({y_.t, what}); }

void Flight::update_aero_models() {
  if (conf_.fairing) {
    aero_plant_ = cached_aero(cfg_.vehicle, conf_, cfg_.aero_options);
    aero_ctl_ = cached_aero(cfg_.vehicle, conf_, fts::d2::AeroOptions{});
  } else {
    aero_plant_ = aero_ctl_ = nullptr;  // no aerodynamics after the fairing [가정]
  }
}

double Flight::thrust_now(double pressure) const {
  if (!engine_on_) return 0.0;
  const StageSpec& s = cfg_.vehicle.stages[conf_.bottom];
  return std::max(0.0, s.thrust_vac - pressure * nozzle_exit_area(cfg_.vehicle, conf_.bottom));
}

double Flight::mdot_now() const {
  if (!engine_on_) return 0.0;
  const StageSpec& s = cfg_.vehicle.stages[conf_.bottom];
  return s.thrust_vac / (s.isp_vac * kG0);
}

void Flight::wind(double t, const Vec3& r, Vec3* w, Vec3* wdot) const {
  *w = {0, 0, 0};
  *wdot = {0, 0, 0};
  const Disturbances& d = cfg_.dist;
  if (!(d.gust_start >= 0) || d.gust_speed == 0) return;
  const double x = (t - d.gust_start) / d.gust_duration;
  if (x < 0 || x > 1) return;
  const LocalFrame lf = world_->local_frame(t, r);
  const double az = az_.relative + d.gust_azimuth;
  const Vec3 e = std::cos(az) * lf.north + std::sin(az) * lf.east;
  const double ph = 2.0 * std::numbers::pi * x;
  const double mag = 0.5 * d.gust_speed * (1.0 - std::cos(ph));
  const double rate = 0.5 * d.gust_speed * std::sin(ph) * 2.0 * std::numbers::pi / d.gust_duration;
  *w = mag * e;
  *wdot = rate * e + cross(World::earth_rate(), *w);  // e turns with the Earth
}

StateDot Flight::derivative(const State& s, Diag* d) const {
  StateDot o;
  const VehicleSpec& v = cfg_.vehicle;
  const MassProperties mp = mass_.properties(conf_, s.prop);
  const double mdot = mdot_now();
  const AtmosphereState atm = world_->atmosphere(s.t, s.r);
  const Vec3 g = world_->gravity(s.t, s.r);
  const Vec3 wE = World::earth_rate();
  Vec3 W, Wd;
  wind(s.t, s.r, &W, &Wd);
  const Vec3 v_air = s.v - cross(wE, s.r) - W;
  const Vec3 vb = rotate_inv(s.q, v_air);
  const Vec3 w_rel = s.w - rotate_inv(s.q, wE);
  // thrust through the gimbal pivot, misalignment fixed in the body
  const double F = thrust_now(atm.pressure);
  const double dp = s.gp + cfg_.dist.misalign_angle * std::cos(cfg_.dist.misalign_azimuth);
  const double dy = s.gy + cfg_.dist.misalign_angle * std::sin(cfg_.dist.misalign_azimuth);
  const double sp = std::sin(dp), sy = std::sin(dy);
  const Vec3 f_thr = F * Vec3{std::sqrt(std::max(0.0, 1.0 - sp * sp - sy * sy)), -sy, sp};
  const Vec3 r_piv{mp.s_cg - mass_.pivot_station(conf_), 0, 0};
  const Vec3 m_thr = cross(r_piv, f_thr);
  // aerodynamics (added mass after the other forces, one fixed-point pass: SPEC 4.3)
  AeroLoads al;
  if (aero_plant_ && atm.rho > 0) {
    FlowState f;
    f.v_rel = vb;
    f.w_rel = w_rel;
    f.density = atm.rho;
    f.sound_speed = atm.sound_speed;
    f.temperature = atm.temperature;
    f.s_cg = mp.s_cg;
    f.engine_on = engine_on_;
    AeroTerms t;
    t.added_mass = false;
    al = aero_plant_->loads(f, cfg_.aero_var, t);
  }
  Vec3 fb = f_thr + al.force;
  Vec3 a = g + rotate(s.q, fb) / mp.mass;
  Vec3 m_ext = m_thr + al.moment + rcs_torque_;
  if (aero_plant_ && atm.rho > 0 && al.speed > 0) {
    const Vec3 vdot_b = rotate_inv(s.q, a - cross(wE, s.v) - Wd) - cross(s.w, vb);
    Vec3 fam, mam;
    aero_plant_->added_mass(atm.rho, mp.s_cg, vdot_b, cfg_.aero_var, &fam, &mam);
    a += rotate(s.q, fam) / mp.mass;
    m_ext += mam;
    al.f_added_mass = fam;
    al.m_added_mass = mam;
    al.force += fam;
    al.moment += mam;
  }
  RotationTerms rt;
  rt.inertia = {mp.ix, mp.it, mp.it};
  rt.inertia_dot = {-mdot * mp.dix_dmp, -mdot * mp.dit_dmp, -mdot * mp.dit_dmp};
  if (!cfg_.inertia_rate) rt.inertia_dot = {};
  rt.mdot = cfg_.jet_damping ? mdot : 0.0;
  rt.r_exit = {mp.s_cg - mass_.exit_station(conf_), 0, 0};
  rt.exit_radius = nozzle_exit_radius(v, conf_.bottom);
  o.w = angular_acceleration(s.w, m_ext, rt);
  o.q = quaternion_rate(s.q, s.w);
  o.r = s.v;
  o.v = a;
  if (engine_on_) o.prop[conf_.bottom] = -mdot;
  const double gpc = engine_on_ ? gp_cmd_ : 0.0, gyc = engine_on_ ? gy_cmd_ : 0.0;
  o.gp = gimbal_rate(s.gp, gpc, cfg_.gimbal).rate;
  o.gy = gimbal_rate(s.gy, gyc, cfg_.gimbal).rate;
  if (d) {
    d->atm = atm;
    d->alt = world_->geodetic(s.t, s.r).h;
    d->q_inf = 0.5 * atm.rho * dot(v_air, v_air);
    d->mach = norm(v_air) / atm.sound_speed;
    d->alpha = std::atan2(std::hypot(vb.y, vb.z), vb.x);
    d->thrust = F;
    d->heating = 0.5 * atm.rho * std::pow(norm(v_air), 3);
    d->v_air_eci = v_air;
    d->v_air_body = vb;
    d->wind_eci = W;
    d->mp = mp;
    d->aero = al;
    d->m_thrust = m_thr;
    d->m_rcs = rcs_torque_;
    RotationTerms rt_full = rt;
    rt_full.mdot = mdot;
    d->rot = rotation_moments(s.w, rt_full);
    d->coriolis_ratio = F > 0 ? 2.0 * mdot * norm(cross(s.w, rt.r_exit)) / F : 0.0;
    if (aero_plant_) {
      d->added_mass_ratio = atm.rho * aero_plant_->volume() / mp.mass;
      d->added_inertia_ratio = atm.rho * aero_plant_->volume_inertia(mp.s_cg) / mp.it;
    }
  }
  return o;
}

PlantCoefficients Flight::compute_plant_coefficients(const State& s, const AtmosphereState& atm) const {
  PlantCoefficients p;
  const MassProperties mp = mass_.properties(conf_, s.prop);
  p.it = mp.it;
  const double F = thrust_now(atm.pressure);
  p.m_delta = F * (mass_.pivot_station(conf_) - mp.s_cg);
  const double mdot = mdot_now();
  const double le = mass_.exit_station(conf_) - mp.s_cg;
  const double re = nozzle_exit_radius(cfg_.vehicle, conf_.bottom);
  p.c_damp = -mdot * mp.dit_dmp + mdot * (le * le + re * re / 4.0);
  Vec3 W, Wd;
  wind(s.t, s.r, &W, &Wd);
  const Vec3 v_air = s.v - cross(World::earth_rate(), s.r) - W;
  const double V = norm(v_air);
  if (aero_ctl_ && atm.rho > 0 && V > 1.0) {
    FlowState f;
    f.density = atm.rho;
    f.sound_speed = atm.sound_speed;
    f.temperature = atm.temperature;
    f.s_cg = mp.s_cg;
    f.engine_on = engine_on_;
    AeroTerms t;
    t.axial = false;
    t.added_mass = false;
    const double da = 1e-4;
    f.v_rel = {V * std::cos(da), 0, V * std::sin(da)};
    const double mp_ = aero_ctl_->loads(f, {}, t).moment.y;
    f.v_rel = {V * std::cos(da), 0, -V * std::sin(da)};
    const double mm_ = aero_ctl_->loads(f, {}, t).moment.y;
    p.m_alpha = (mp_ - mm_) / (2 * da);
    f.v_rel = {V, 0, 0};
    const double dq = 1e-4;
    f.w_rel = {0, dq, 0};
    const double qp = aero_ctl_->loads(f, {}, t).moment.y;
    f.w_rel = {0, -dq, 0};
    const double qm = aero_ctl_->loads(f, {}, t).moment.y;
    p.c_damp += -(qp - qm) / (2 * dq);
  }
  return p;
}

void Flight::schedule(const AtmosphereState& atm) {
  plant_ = compute_plant_coefficients(y_, atm);
  const double wn = design_wn(cfg_.ctl, plant_);
  gains_ = design_pitch(plant_, wn, cfg_.ctl.zeta, cfg_.gimbal.tau, cfg_.ctl.integral_ratio);
  if (engine_on_) {  // the gimbal design is in use only while an engine burns
    m_.p3_min = std::min(m_.p3_min, gains_.p3);
    if (!(gains_.p3 > 0)) m_.p3_ok = false;
  }
}

double Flight::attitude_error_now() const { return attitude_error_angle(y_.q, cmdgen_.command()); }
Vec3 Flight::attitude_error_vector() const { return attitude_error(y_.q, cmdgen_.command()); }

void Flight::control(const Diag& /*d*/, double frame_len) {
  const Vec3 e = attitude_error(y_.q, cmdgen_.command());
  const Vec3 edot = rotate_inv(y_.q, cmdgen_.rate()) - y_.w;
  if (engine_on_) {
    gp_cmd_ = gains_.kp * e.y + gains_.kd * edot.y + ui_p_;
    gy_cmd_ = gains_.kp * e.z + gains_.kd * edot.z + ui_y_;
    // integral (u_i' = ki e) with conditional integration as anti-windup: hold while the actual
    // angle sits at the stop and both the command and the integral push further outward.
    // (Rate-limited transients do not hold the integral: they are short and the angle keeps
    // moving.)
    const double lim = cfg_.gimbal.angle_max;
    auto hold = [&](double delta, double cmd, double di) {
      return std::fabs(delta) >= lim && cmd * delta > 0 && std::fabs(cmd) > std::fabs(delta) && di * delta > 0;
    };
    const double dip = gains_.ki * e.y * frame_len, diy = gains_.ki * e.z * frame_len;
    if (!hold(y_.gp, gp_cmd_, dip)) ui_p_ += dip;
    if (!hold(y_.gy, gy_cmd_, diy)) ui_y_ += diy;
  } else {
    gp_cmd_ = gy_cmd_ = 0.0;
    ui_p_ = ui_y_ = 0.0;  // reset for the next ignition
  }
  const MassProperties mp = mass_.properties(conf_, y_.prop);
  const int k = conf_.bottom;
  const Vec3 tmax{cfg_.rcs.roll[k], cfg_.rcs.pitch_yaw[k], cfg_.rcs.pitch_yaw[k]};
  bool sat = false;
  rcs_torque_ = thruster_torque(e, edot, {mp.ix, mp.it, mp.it}, cfg_.ctl.rcs_wn, cfg_.ctl.rcs_zeta, tmax,
                                true, !engine_on_, &sat);
  rcs_sat_run_ = sat ? rcs_sat_run_ + cfg_.control_dt : 0.0;
  m_.max_rcs_sat_episode = std::max(m_.max_rcs_sat_episode, rcs_sat_run_);
}

void Flight::shift_cg(const MassProperties& before, double front_before) {
  const MassProperties after = mass_.properties(conf_, y_.prop);
  const double x_old = before.s_cg + front_before;
  const double x_new = after.s_cg + conf_.front_station(cfg_.vehicle);
  const Vec3 d{-(x_new - x_old), 0, 0};  // body x is forward, stations rearward
  y_.r = y_.r + rotate(y_.q, d);
  y_.v = y_.v + rotate(y_.q, cross(y_.w, d));
}

void Flight::separate_stage() {
  const MassProperties before = mass_.properties(conf_, y_.prop);
  const double front = conf_.front_station(cfg_.vehicle);
  const int k = conf_.bottom;
  event("stage " + std::to_string(k + 1) + " burnout and separation");
  y_.prop[k] = 0;
  conf_.bottom = k + 1;
  shift_cg(before, front);
  y_.w = y_.w + cfg_.dist.sep_rate;
  y_.gp = y_.gy = 0;  // new engine
  windows_.push_back({y_.t, y_.t + cfg_.window});
  engine_on_ = false;
  seg_ = Seg::Coast;
  seg_end_ = y_.t + cfg_.stage_coast;
  stage1_separated_ = true;
  update_aero_models();
  next_schedule_ = -1;
}

void Flight::separate_fairing() {
  const MassProperties before = mass_.properties(conf_, y_.prop);
  const double front = conf_.front_station(cfg_.vehicle);
  conf_.fairing = false;
  shift_cg(before, front);
  update_aero_models();
  event("fairing separation");
  next_schedule_ = -1;
}

void Flight::record(const Diag& d) {
  const double t = y_.t;
  const Vec3 e = attitude_error(y_.q, cmdgen_.command());
  const double err = attitude_error_angle(y_.q, cmdgen_.command());
  bool in_window = false;
  for (const auto& w : windows_)
    if (t >= w.first && t <= w.second) in_window = true;
  if (in_window) {
    if (err > m_.max_err_window) m_.max_err_window = err, m_.t_max_err_window = t;
  } else if (err > m_.max_err_outside) {
    m_.max_err_outside = err, m_.t_max_err_outside = t;
  }
  rec_.push_back({static_cast<float>(t), static_cast<float>(d.q_inf), static_cast<float>(d.alpha),
                  static_cast<float>(err)});
  if (d.q_inf > m_.q_max) m_.q_max = d.q_inf, m_.t_q_max = t;
  if (d.q_inf >= 1000.0) m_.max_alpha_atmos = std::max(m_.max_alpha_atmos, d.alpha);
  // gimbal saturation (SPEC 9): either axis at the stop or rate-limited; gaps shorter than
  // rules::kSaturationGapBridgeS are bridged [가정]. Episode length = last saturated frame end - episode start.
  if (engine_on_) {
    const GimbalRate rp = gimbal_rate(y_.gp, gp_cmd_, cfg_.gimbal);
    const GimbalRate ry = gimbal_rate(y_.gy, gy_cmd_, cfg_.gimbal);
    const bool sat = rp.angle_saturated || rp.rate_saturated || ry.angle_saturated || ry.rate_saturated;
    if (sat) {
      if (sat_ep_start_ < 0 || t - sat_last_ > rules::kSaturationGapBridgeS + 0.5 * cfg_.control_dt)
        sat_ep_start_ = t;
      sat_last_ = t;
      m_.total_sat_time += cfg_.control_dt;
      const double ep = t + cfg_.control_dt - sat_ep_start_;
      if (ep > m_.max_sat_episode) m_.max_sat_episode = ep, m_.t_max_sat_episode = sat_ep_start_;
    }
    m_.max_gimbal = std::max({m_.max_gimbal, std::fabs(y_.gp), std::fabs(y_.gy)});
    m_.max_gimbal_rate = std::max({m_.max_gimbal_rate, std::fabs(rp.rate), std::fabs(ry.rate)});
  } else {
    sat_ep_start_ = -1;  // a new engine starts a new count
  }
  m_.max_coriolis_ratio = std::max(m_.max_coriolis_ratio, d.coriolis_ratio);
  m_.max_added_mass_ratio = std::max(m_.max_added_mass_ratio, d.added_mass_ratio);
  m_.max_added_inertia_ratio = std::max(m_.max_added_inertia_ratio, d.added_inertia_ratio);
  if (cfg_.log_dt > 0 && t >= next_log_ - 1e-9) {
    next_log_ = t + cfg_.log_dt;
    LogRow L{};
    L.t = t;
    L.alt = d.alt;
    L.speed_air = norm(d.v_air_eci);
    L.q_inf = d.q_inf;
    L.mach = d.mach;
    L.alpha = d.alpha;
    L.err = err;
    L.err_r = e.x;
    L.err_p = e.y;
    L.err_y = e.z;
    L.gp = y_.gp;
    L.gy = y_.gy;
    L.gp_cmd = engine_on_ ? gp_cmd_ : 0;
    L.gy_cmd = engine_on_ ? gy_cmd_ : 0;
    L.mass = d.mp.mass;
    L.s_cg = d.mp.s_cg;
    L.it = d.mp.it;
    L.thrust = d.thrust;
    // damping coefficients (pitch): aero -dM/dq of the plant model, variable-mass terms
    if (aero_plant_ && d.atm.rho > 0 && L.speed_air > 1) {
      FlowState f;
      f.v_rel = d.v_air_body;
      f.density = d.atm.rho;
      f.sound_speed = d.atm.sound_speed;
      f.temperature = d.atm.temperature;
      f.s_cg = d.mp.s_cg;
      AeroTerms tt;
      tt.added_mass = false;
      tt.axial = false;
      const Vec3 w0 = y_.w - rotate_inv(y_.q, World::earth_rate());
      const double dq = 1e-4;
      f.w_rel = w0 + Vec3{0, dq, 0};
      const double mp_ = aero_plant_->loads(f, cfg_.aero_var, tt).moment.y;
      f.w_rel = w0 - Vec3{0, dq, 0};
      const double mm_ = aero_plant_->loads(f, cfg_.aero_var, tt).moment.y;
      L.c_aero = -(mp_ - mm_) / (2 * dq);
    }
    const double mdot = mdot_now();
    const double le = mass_.exit_station(conf_) - d.mp.s_cg;
    const double re = nozzle_exit_radius(cfg_.vehicle, conf_.bottom);
    L.c_jet = mdot * (le * le + re * re / 4.0);
    L.idot_t = -mdot * d.mp.dit_dmp;
    L.coriolis_ratio = d.coriolis_ratio;
    L.rcs_x = rcs_torque_.x;
    L.rcs_y = rcs_torque_.y;
    L.rcs_z = rcs_torque_.z;
    L.wn = gains_.wn;
    L.kp = gains_.kp;
    L.kd = gains_.kd;
    L.m_alpha = plant_.m_alpha;
    L.m_delta = plant_.m_delta;
    L.lambda_aero = gains_.lambda_aero;
    L.gust = norm(d.wind_eci);
    L.phase = static_cast<double>(cmdgen_.phase()) + (engine_on_ ? 0.0 : 10.0);
    L.wx = y_.w.x;
    L.wy = y_.w.y;
    L.wz = y_.w.z;
    L.heating = d.heating;
    log_.push_back(L);
  }
}

void Flight::step_frame() {
  if (done_) return;
  const VehicleSpec& v = cfg_.vehicle;
  // frame length, shortened to a known event time
  double len = cfg_.control_dt;
  bool event_due = false;
  double t_event = 1e300;
  if (seg_ == Seg::Burn) {
    t_event = y_.t + (y_.prop[conf_.bottom] - prop_end_) / mdot_now();
  } else {
    t_event = seg_end_;
  }
  if (t_event - y_.t <= len + 1e-9) {
    len = std::max(0.0, t_event - y_.t);
    event_due = true;
  }
  // command (advanced to the frame start), schedule, control law
  {
    // SPEC 6: the guidance does not know the gust. It follows v - w_E x r, and the phase
    // switches (40 m/s, 1 kPa) use the same velocity. cmd_sees_gust flies the first-result
    // behaviour (reported variant only).
    Vec3 v_cmd = y_.v - cross(World::earth_rate(), y_.r);
    if (cfg_.cmd_sees_gust) {
      Vec3 W, Wd;
      wind(y_.t, y_.r, &W, &Wd);
      v_cmd = v_cmd - W;
    }
    CommandInputs in{y_.t, y_.r, y_.v, v_cmd, 0.5 * last_.atm.rho * dot(v_cmd, v_cmd)};
    const double dt_cmd = y_.t - (rec_.empty() ? y_.t : static_cast<double>(last_cmd_t_));
    if (freeze_cmd_) cmdgen_.hold();
    else cmdgen_.update(*world_, in, dt_cmd);
    last_cmd_t_ = y_.t;
  }
  if (y_.t >= next_schedule_) {
    schedule(world_->atmosphere(y_.t, y_.r));
    next_schedule_ = y_.t + cfg_.schedule_dt;
  }
  control(last_, len);
  // integrate the frame
  if (len > 0) {
    const int n = std::max(1, static_cast<int>(std::ceil(len / cfg_.dt - 1e-9)));
    const double h = len / n;
    for (int i = 0; i < n; ++i) {
      Diag dg;
      const StateDot k1 = derivative(y_, i == 0 ? &dg : nullptr);
      if (i == 0) {
        last_ = dg;
        record(dg);
      }
      const StateDot k2 = derivative(advance(y_, k1, h / 2));
      const StateDot k3 = derivative(advance(y_, k2, h / 2));
      const StateDot k4 = derivative(advance(y_, k3, h));
      y_ = advance(y_, combine4(k1, k2, k3, k4), h);
      y_.q = normalized(y_.q);
      const double lim = cfg_.gimbal.angle_max;  // the stop holds the actual angle
      y_.gp = clampd(y_.gp, -lim, lim);
      y_.gy = clampd(y_.gy, -lim, lim);
    }
    for (double& p : y_.prop) p = std::max(0.0, p);
    ++m_.frames;
    const bool fin = std::isfinite(y_.r.x + y_.r.y + y_.r.z + y_.v.x + y_.v.y + y_.v.z + y_.q.w + y_.q.x +
                                   y_.q.y + y_.q.z + y_.w.x + y_.w.y + y_.w.z + y_.gp + y_.gy);
    if (!fin) {
      m_.finite = false;
      done_ = true;
      event("state not finite: flight stopped");
      return;
    }
  }
  if (event_due) {
    y_.t = t_event;
    const int last = v.n_stages() - 1;
    switch (seg_) {
      case Seg::Burn:
        if (conf_.bottom < last) {
          separate_stage();
        } else if (cfg_.restart_test && prop_end_ > 0) {
          event("last stage first shutdown (restart test)");
          y_.prop[conf_.bottom] = prop_end_;
          engine_on_ = false;
          seg_ = Seg::RestartCoast;
          seg_end_ = y_.t + cfg_.restart_coast;
          cmdgen_.start_maneuver(y_.t);
          next_schedule_ = -1;
        } else {
          event("final shutdown");
          engine_on_ = false;
          seg_ = Seg::Done;
          done_ = true;
        }
        break;
      case Seg::Coast:
        engine_on_ = true;
        seg_ = Seg::Burn;
        prop_end_ = (conf_.bottom == last && cfg_.restart_test)
                        ? v.stages[conf_.bottom].prop_mass * (1.0 - cfg_.restart_fraction)
                        : 0.0;
        event("stage " + std::to_string(conf_.bottom + 1) + " ignition");
        next_schedule_ = -1;
        break;
      case Seg::RestartCoast:
        engine_on_ = true;
        seg_ = Seg::RestartBurn;
        seg_end_ = y_.t + cfg_.restart_burn;
        windows_.push_back({y_.t, y_.t + cfg_.window});
        event("last stage re-ignition");
        next_schedule_ = -1;
        break;
      case Seg::RestartBurn:
        event("end of the restart burn");
        engine_on_ = false;
        seg_ = Seg::Done;
        done_ = true;
        break;
      case Seg::Done:
        done_ = true;
        break;
    }
  }
  // fairing: after stage-1 separation, when 1/2 rho v^3 first falls below 1135 W/m^2
  if (!done_ && conf_.fairing && stage1_separated_) {
    const AtmosphereState atm = world_->atmosphere(y_.t, y_.r);
    const Vec3 va = y_.v - cross(World::earth_rate(), y_.r);
    const double heat = 0.5 * atm.rho * std::pow(norm(va), 3);
    if (heat < kFairingHeating) {
      m_.max_heating_at_fairing = heat;
      m_.q_at_fairing = 0.5 * atm.rho * dot(va, va);
      separate_fairing();
    }
  }
  if (y_.t >= cfg_.t_max) done_ = true;
}

void Flight::run() {
  const auto t0 = std::chrono::steady_clock::now();
  while (!done_) step_frame();
  m_.cpu_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  finish();
}

void Flight::finish() {
  m_.t_end = y_.t;
  {  // all planned events done (SPEC 9)
    const int n = cfg_.vehicle.n_stages();
    int seps = 0, igns = 0, reign = 0, end = 0;
    for (const FlightEvent& e : events_) {
      if (e.what.find("burnout and separation") != std::string::npos) ++seps;
      if (e.what.find("stage ") == 0 && e.what.find("ignition") != std::string::npos) ++igns;
      if (e.what == "last stage re-ignition") ++reign;
      if (e.what == "end of the restart burn" || e.what == "final shutdown") ++end;
    }
    m_.events_ok = seps == n - 1 && igns == n - 1 && end == 1 && (!cfg_.restart_test || reign == 1) &&
                   m_.finite;
    const double vals[] = {m_.max_err_outside, m_.max_err_window, m_.max_alpha_maxq, m_.max_sat_episode};
    for (double v : vals)
      if (!std::isfinite(v)) m_.finite = false;
    if (!m_.finite) m_.events_ok = false;
  }
  std::vector<double> ignitions;
  double t_sep1 = 1e300;
  for (const FlightEvent& e : events_) {
    if (e.what.find("ignition") != std::string::npos) ignitions.push_back(e.t);
    if (e.what.find("separation") != std::string::npos && e.what.find("stage") != std::string::npos)
      t_sep1 = std::min(t_sep1, e.t);
  }
  m_.t_sep1 = t_sep1;
  const Disturbances& d = cfg_.dist;
  for (const FrameRecord& r : rec_) {
    const double t = r.t, err = r.err;
    if (r.q >= rules::kMaxQRegionFraction * m_.q_max) m_.max_alpha_maxq = std::max(m_.max_alpha_maxq, static_cast<double>(r.alpha));
    if (t < t_sep1) m_.err_stage1 = std::max(m_.err_stage1, err);
    if (d.gust_start >= 0 && t >= d.gust_start - 1 && t <= d.gust_start + d.gust_duration + 7)
      m_.err_gust = std::max(m_.err_gust, err);
    for (double ti : ignitions)
      if (t >= ti && t <= ti + 5) m_.err_ignition = std::max(m_.err_ignition, err);
    bool in_window = false;
    for (const auto& w : windows_)
      if (t >= w.first && t <= w.second) in_window = true;
    if (t >= t_sep1 && !in_window) m_.err_upper = std::max(m_.err_upper, err);
  }
  const double mu = c::GM_EARTH, rn = norm(y_.r), vn = norm(y_.v);
  const double a = 1.0 / (2.0 / rn - vn * vn / mu);
  const Vec3 h = cross(y_.r, y_.v);
  const double e = std::sqrt(std::max(0.0, 1.0 - dot(h, h) / (mu * a)));
  m_.apogee_alt = a * (1 + e) - c::WGS84_A;
  m_.perigee_alt = a * (1 - e) - c::WGS84_A;
  m_.final_alt = world_->geodetic(y_.t, y_.r).h;
  m_.final_speed = vn;
}

}  // namespace fts::d3
