#include "planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>

#include "aero_dist.hpp"
#include "azimuth.hpp"
#include "d3_math.hpp"
#include "fts/constants.hpp"
#include "mass_model.hpp"

namespace fts::d4 {

using fts::d3::Quat;
using fts::d3::VehicleSpec;

namespace {
constexpr double kG0 = 9.80665;
constexpr double kPi = std::numbers::pi;

// Reference aero model of a configuration with the fairing (same construction as the D3 flight).
const fts::d3::DistributedAero* aero_for(const VehicleSpec& v, int bottom) {
  static std::map<std::string, std::unique_ptr<fts::d3::DistributedAero>> cache;
  const fts::d3::Configuration conf{bottom, true};
  char key[160];
  std::snprintf(key, sizeof key, "%s|%.6f|%.6f|%d", v.name.c_str(), v.diameter, conf.length(v), bottom);
  auto it = cache.find(key);
  if (it != cache.end()) return it->second.get();
  fts::d2::AeroGeometry g;
  g.diameter = v.diameter;
  g.length = conf.length(v);
  g.nose_length = v.fairing_length;
  g.nose_shape = fts::d2::NoseShape::TangentOgive;
  g.nozzle_exit_area = fts::d3::nozzle_exit_area(v, bottom);
  auto p = std::make_unique<fts::d3::DistributedAero>(g, fts::d2::AeroOptions{});
  const fts::d3::DistributedAero* raw = p.get();
  cache.emplace(key, std::move(p));
  return raw;
}

struct Y {
  Vec3 r, v;
  double prop[3] = {0, 0, 0};
  double loss[5] = {0, 0, 0, 0, 0};  // ideal, pressure, drag, gravity, steering
};
Y add(const Y& y, const Y& d, double h) {
  Y o = y;
  o.r = y.r + h * d.r;
  o.v = y.v + h * d.v;
  for (int k = 0; k < 3; ++k) o.prop[k] += h * d.prop[k];
  for (int k = 0; k < 5; ++k) o.loss[k] += h * d.loss[k];
  return o;
}
Y comb(const Y& y, const Y& k1, const Y& k2, const Y& k3, const Y& k4, double h) {
  Y o = y;
  const double s = h / 6.0;
  o.r = y.r + s * (k1.r + 2.0 * k2.r + 2.0 * k3.r + k4.r);
  o.v = y.v + s * (k1.v + 2.0 * k2.v + 2.0 * k3.v + k4.v);
  for (int k = 0; k < 3; ++k) o.prop[k] += s * (k1.prop[k] + 2.0 * k2.prop[k] + 2.0 * k3.prop[k] + k4.prop[k]);
  for (int k = 0; k < 5; ++k) o.loss[k] += s * (k1.loss[k] + 2.0 * k2.loss[k] + 2.0 * k3.loss[k] + k4.loss[k]);
  return o;
}

enum class Law { Vertical, Kick, Hold, AirRelative };
enum class Seg { Burn, StageCoast, Done };

class Sim {
 public:
  Sim(const PlanConfig& c, const Environment& env) : c_(c), env_(env), g_(c.guidance, c.vehicle, env) {}
  PlanFlight run(const PlanStart* start);

 private:
  double mass(const Y& y) const {
    const VehicleSpec& v = c_.vehicle;
    double m = v.payload_mass + (fairing_ ? v.fairing_mass : 0.0);
    for (int k = stage_; k < v.n_stages(); ++k) m += v.stages[k].dry_mass + y.prop[k];
    return m;
  }
  Vec3 up(double t) const { return fts::ecef_to_eci(up0_ecef_, env_.earth_angle(t)); }
  Vec3 hz(double t) const { return fts::ecef_to_eci(h0_ecef_, env_.earth_angle(t)); }
  Quat from_direction(const Vec3& xin) const {
    const Vec3 x = normalized(xin);
    const Vec3 yv = normalized(y_ref_ - dot(y_ref_, x) * x);
    return fts::d3::from_axes(x, yv, cross(x, yv));
  }
  Vec3 thrust_dir(double t) const {
    if (c_.instant_steering) return g_.peg_active() ? g_.direction(t) : raw_dir_;
    const double nw = norm(w0_);
    Quat q = q0_;
    if (nw > 0) q = fts::d3::from_axis_angle(w0_ / nw, nw * (t - t0_)) * q0_;
    return fts::d3::rotate(q, {1, 0, 0});
  }
  Y deriv(double t, const Y& y) const;
  Y step(const Y& y, double t, double h) const {
    const Y k1 = deriv(t, y);
    const Y k2 = deriv(t + 0.5 * h, add(y, k1, 0.5 * h));
    const Y k3 = deriv(t + 0.5 * h, add(y, k2, 0.5 * h));
    const Y k4 = deriv(t + h, add(y, k3, h));
    return comb(y, k1, k2, k3, k4, h);
  }
  Nav nav(double t, const Y& y, bool need_q) const;
  Vec3 law_direction(double t, const Y& y) const;
  void separate(double t, const Y& y);

  const PlanConfig& c_;
  const Environment& env_;
  Guidance g_;
  fts::d3::AttitudeFollower follow_;
  Vec3 up0_ecef_, h0_ecef_, y_ref_;
  Law law_ = Law::Vertical;
  Seg seg_ = Seg::Burn;
  int stage_ = 0;
  bool fairing_ = true, engine_on_ = true, sep1_ = false, cut1_done_ = false;
  double seg_end_ = 0, t_kick_ = -1;
  // command of the current step
  Quat q0_;
  Vec3 w0_, raw_dir_;
  double t0_ = 0, t_upd_ = 0;
  double dropped_ = 0, burned_ = 0;
  std::array<double, 3> burn_time_{};
  const fts::d3::DistributedAero* aero_ = nullptr;
};

Y Sim::deriv(double t, const Y& y) const {
  Y d;
  const VehicleSpec& v = c_.vehicle;
  const double m = mass(y);
  const Vec3 g = env_.gravity(t, y.r);
  const Vec3 u = thrust_dir(t);
  AtmosphereState atm{0, 0, 0, 340};
  const bool need_atm = env_.has_atmosphere() && (fairing_ || engine_on_);
  if (need_atm) atm = env_.atmosphere(t, y.r);
  double F = 0, Fvac = 0, mdot = 0;
  if (engine_on_) {
    const fts::d3::StageSpec& s = v.stages[stage_];
    Fvac = s.thrust_vac;
    F = std::max(0.0, Fvac - atm.pressure * fts::d3::nozzle_exit_area(v, stage_));
    mdot = Fvac / (s.isp_vac * kG0);
    d.prop[stage_] = -mdot;
  }
  Vec3 a = g + (F / m) * u;
  const Vec3 wE{0, 0, c::OMEGA_EARTH};
  const Vec3 vair = y.v - cross(wE, y.r);
  const double V = norm(vair);
  double D = 0;
  if (fairing_ && atm.rho > 0 && V > 0) {
    const double q = 0.5 * atm.rho * V * V;
    const double re = fts::d2::reynolds_number(atm.rho, V, aero_->length(), atm.temperature);
    const double ca = aero_->model().evaluate(V / atm.sound_speed, 0.0, re, engine_on_, atm.temperature).ca;
    D = q * aero_->reference_area() * ca;
    a = a - (D / m) * u;  // axial force at zero angle of attack (S2: no normal force)
  }
  d.r = y.v;
  d.v = a;
  if (!cut1_done_) {
    const Vec3 vh = V > 1.0 ? vair / V : u;
    const double cu = dot(u, vh);
    d.loss[0] = Fvac / m;
    d.loss[1] = (Fvac - F) / m;
    d.loss[2] = D / m * cu;
    d.loss[3] = -dot(g - cross(wE, cross(wE, y.r)), vh);
    d.loss[4] = F / m * (1.0 - cu);
  }
  return d;
}

Nav Sim::nav(double t, const Y& y, bool need_q) const {
  Nav n;
  n.t = t;
  n.r = y.r;
  n.v = y.v;
  n.mass = mass(y);
  n.stage = stage_;
  n.fairing = fairing_;
  n.engine_on = engine_on_;
  n.stage_coast = seg_ == Seg::StageCoast;
  n.coast_end = seg_end_;
  for (int k = 0; k < 3; ++k) n.prop[k] = y.prop[k];
  if (need_q && env_.has_atmosphere()) {
    const AtmosphereState a = env_.atmosphere(t, y.r);
    const Vec3 vair = y.v - cross(Vec3{0, 0, c::OMEGA_EARTH}, y.r);
    n.q_inf = 0.5 * a.rho * dot(vair, vair);
  }
  return n;
}

Vec3 Sim::law_direction(double t, const Y& y) const {
  const Vec3 vair = y.v - cross(Vec3{0, 0, c::OMEGA_EARTH}, y.r);
  switch (law_) {
    case Law::Vertical: return up(t);
    case Law::Kick: {
      const double a = std::min(c_.theta_k, c_.kick_rate * (t - t_kick_));
      return std::cos(a) * up(t) + std::sin(a) * hz(t);
    }
    case Law::Hold: return std::cos(c_.theta_k) * up(t) + std::sin(c_.theta_k) * hz(t);
    case Law::AirRelative: return vair;
  }
  return vair;
}

void Sim::separate(double /*t*/, const Y& y) {
  const VehicleSpec& v = c_.vehicle;
  dropped_ += v.stages[stage_].dry_mass + y.prop[stage_];
  ++stage_;
  if (fairing_) aero_ = aero_for(v, stage_);
}

PlanFlight Sim::run(const PlanStart* start) {
  const auto clk0 = std::chrono::steady_clock::now();
  PlanFlight out;
  const VehicleSpec& v = c_.vehicle;
  const int last = v.n_stages() - 1;
  Y y;
  double t = 0;
  // launch direction and initial attitude (same construction as the D3 flight)
  const LaunchInfo li = launch_info(c_, env_);
  out.psi = std::isnan(c_.psi) ? li.psi : c_.psi;
  out.sigma_i = li.sigma_i;
  out.theta_k = c_.theta_k;
  const LocalFrame f0 = env_.site_frame(0.0);
  const Vec3 h0 = std::cos(out.psi) * f0.north + std::sin(out.psi) * f0.east;
  const double th0 = env_.earth_angle(0.0);
  up0_ecef_ = fts::eci_to_ecef(f0.up, th0);
  h0_ecef_ = fts::eci_to_ecef(h0, th0);
  y_ref_ = normalized(cross(h0, f0.up));
  if (start) {
    t = start->t;
    y.r = start->r;
    y.v = start->v;
    for (int k = 0; k < 3; ++k) y.prop[k] = start->prop[k];
    stage_ = start->stage;
    fairing_ = start->fairing;
    sep1_ = stage_ > 0;
    law_ = Law::AirRelative;
  } else {
    for (int k = 0; k < v.n_stages(); ++k) y.prop[k] = v.stages[k].prop_mass;
    fts::d3::MassModel mm(v);
    fts::d3::PropArray pa{};
    for (int k = 0; k < v.n_stages(); ++k) pa[k] = v.stages[k].prop_mass;
    const fts::d3::Configuration conf{0, v.fairing_length > 0};
    const double h_cg = conf.length(v) - mm.properties(conf, pa).s_cg;  // nozzle exit on the pad
    y.r = env_.site_position(0.0, h_cg);
    y.v = cross(Vec3{0, 0, c::OMEGA_EARTH}, y.r);
    fairing_ = v.fairing_length > 0;
  }
  if (fairing_) aero_ = aero_for(v, stage_);
  const double m_initial = mass(y);
  {
    const Vec3 x0 = start ? normalized(y.v) : f0.up;
    q0_ = from_direction(x0);
    follow_ = fts::d3::AttitudeFollower(c_.follow, q0_);
  }
  t_upd_ = t;
  double next_table = 0;
  bool peg_seen = false;
  bool prev_prog_dir_valid = false;
  Vec3 last_prog_dir;
  const double h_lo_radius = kRref + c_.guidance.target.h_lo();
  if (c_.record_states) out.states.push_back({t, y.r, y.v, mass(y), stage_});
  while (true) {
    // guidance at the step start
    const bool guid_relevant = stage_ >= c_.guidance.peg_start_stage || g_.peg_active();
    if (guid_relevant && seg_ != Seg::Done) {
      const bool need_q = !g_.peg_active();
      const Nav n = nav(t, y, need_q);
      g_.update(n);
      if (g_.stats().failed()) {
        out.fail = g_.stats().failures > 0 ? "PEG convergence failure" : "guidance failure (cutoff condition)";
        break;
      }
    }
    // command at the step start
    Vec3 dir;
    const bool peg = g_.peg_active();
    if (peg) dir = g_.direction(t);
    else dir = law_direction(t, y);
    raw_dir_ = dir;
    if (!c_.instant_steering) {
      if (t > t_upd_) follow_.update(from_direction(dir), t - t_upd_, seg_ == Seg::StageCoast);
      t_upd_ = t;
      q0_ = follow_.q();
      w0_ = follow_.w();
    }
    t0_ = t;
    if (peg && !peg_seen) {
      peg_seen = true;
      if (prev_prog_dir_valid) out.ang_prog_peg = std::acos(std::clamp(dot(normalized(last_prog_dir), normalized(dir)), -1.0, 1.0));
    }
    if (!peg) {
      last_prog_dir = thrust_dir(t);
      prev_prog_dir_valid = true;
    }
    if (peg && !cut1_done_ && (g_.phase() == GuidePhase::Burn1 || g_.phase() == GuidePhase::Frozen1))
      out.max_rate_cmd = std::max(out.max_rate_cmd, norm(w0_));
    // step end: known event times
    double t1 = t + c_.h_plan;
    double t_burnout = 1e300;
    if (seg_ == Seg::Burn && engine_on_) {
      const double mdot = v.stages[stage_].thrust_vac / (v.stages[stage_].isp_vac * kG0);
      if (stage_ < last || !c_.continue_after_depletion) t_burnout = t + y.prop[stage_] / mdot;
    }
    const double t_kick_end = law_ == Law::Kick ? t_kick_ + c_.theta_k / c_.kick_rate : 1e300;
    const double t_known = std::min({t_burnout, seg_ == Seg::StageCoast ? seg_end_ : 1e300, t_kick_end,
                                     g_.next_event_time(), c_.t_max});
    bool known_due = false;
    if (t_known <= t1 + 1e-9) {
      t1 = std::max(t_known, t);
      known_due = true;
    }
    const double h = t1 - t;
    Y y1 = h > 0 ? step(y, t, h) : y;
    // condition events inside the step
    const Nav n0 = nav(t, y, false);
    const int arm_state = g_.cutoff_state(n0);
    const bool armed = arm_state >= 1;
    auto ev = [&](int k, double tt, const Y& s) -> double {
      const Vec3 vair = s.v - cross(Vec3{0, 0, c::OMEGA_EARTH}, s.r);
      switch (k) {
        case 0: return norm(vair) - c_.vertical_speed;
        case 1: return std::acos(std::clamp(dot(vair, up(tt)) / std::max(norm(vair), 1e-9), -1.0, 1.0)) - c_.theta_k;
        case 2: {
          const AtmosphereState a = env_.atmosphere(tt, s.r);
          return c_.fairing_heating - 0.5 * a.rho * std::pow(norm(vair), 3);
        }
        case 3: return g_.cutoff_value(s.r, s.v);
      }
      return -1;
    };
    const bool active[4] = {law_ == Law::Vertical, law_ == Law::Hold, fairing_ && sep1_ && env_.has_atmosphere(), armed};
    const double tol[4] = {1e-9, 1e-13, 1e-7, c_.guidance.cutoff_tol};
    int which = -1;
    double tau_best = h;
    Y y_best = y1;
    if (h > 0) {
      for (int k = 0; k < 4; ++k) {
        if (!active[k]) continue;
        const double g0 = ev(k, t, y), g1 = ev(k, t1, y1);
        if (k == 3) g_.note_cutoff_step(g0, g1, t);
        if (!(g0 < 0 && g1 >= 0)) continue;
        // Illinois on the step length
        double a = 0, b = h, fa = g0, fb = g1, tau = h;
        Y ys = y1;
        int side = 0;
        for (int it = 0; it < 100; ++it) {
          tau = (a * fb - b * fa) / (fb - fa);
          ys = step(y, t, tau);
          const double fm = ev(k, t + tau, ys);
          if (std::fabs(fm) <= tol[k] && fm >= -tol[k]) break;
          if (fm < 0) {
            a = tau;
            fa = fm;
            if (side == -1) fb *= 0.5;
            side = -1;
          } else {
            b = tau;
            fb = fm;
            if (side == 1) fa *= 0.5;
            side = 1;
          }
          if (b - a < 1e-12) break;
        }
        if (tau < tau_best || which < 0) {
          tau_best = tau;
          y_best = ys;
          which = k;
        }
      }
    }
    if (arm_state == 2) {  // armed with the condition already past its target: cut here (late)
      which = 3;
      tau_best = 0;
      y_best = y;
    }
    // accumulate burn time (V8)
    const double h_used = which >= 0 ? tau_best : h;
    if (engine_on_) burn_time_[stage_] += h_used;
    // table samples inside [t, t + h_used)
    if (c_.record_table && !cut1_done_) {
      while (next_table < t + h_used - 1e-12 || (h_used == 0 && next_table <= t)) {
        if (next_table >= t - 1e-12) out.table.push_back({next_table, normalized(thrust_dir(next_table))});
        next_table += c_.table_dt;
        if (h_used == 0) break;
      }
    }
    ++out.steps;
    if (which >= 0) {
      y = y_best;
      t = t + tau_best;
      known_due = false;  // the condition event comes first
      switch (which) {
        case 0:
          law_ = Law::Kick;
          t_kick_ = t;
          out.t_vertical = t;
          break;
        case 1:
          law_ = Law::AirRelative;
          out.t_hold_end = t;
          break;
        case 2:
          fairing_ = false;
          aero_ = nullptr;
          dropped_ += v.fairing_mass;
          out.t_fairing = t;
          out.alt_fairing = env_.altitude(t, y.r);
          break;
        case 3: {
          const double fres = std::fabs(g_.cutoff_value(y.r, y.v));
          engine_on_ = false;
          const bool first = !cut1_done_;
          if (first) {
            out.t_cut1 = t;
            out.r_cut1 = y.r;
            out.v_cut1 = y.v;
            out.f_resid1 = fres;
            out.losses = {y.loss[0], y.loss[1], y.loss[2], y.loss[3], y.loss[4]};
            cut1_done_ = true;
          } else {
            out.t_cut2 = t;
            out.f_resid2 = fres;
          }
          if (stage_ < last) separate(t, y);  // a reduced plan cut an earlier stage: drop it
          const double t_ig = g_.after_cutoff(nav(t, y, false));
          if (t_ig > 0) {
            for (int k = 0; k < 3; ++k) {}  // propellant unchanged in the coast
            y.r = g_.r_ig();
            y.v = g_.v_ig();
            t = t_ig;
            out.t_ig = t_ig;
            engine_on_ = true;
            seg_ = Seg::Burn;
            follow_ = fts::d3::AttitudeFollower(c_.follow, from_direction(g_.direction(t_ig)));
            t_upd_ = t;
          } else {
            seg_ = Seg::Done;
          }
          break;
        }
      }
    } else {
      y = y1;
      t = t1;
    }
    if (known_due) {
      if (seg_ == Seg::Burn && t >= t_burnout - 1e-9 && engine_on_) {
        if (stage_ < last) {
          if (stage_ == 0) {
            out.t_sep1 = t;
            out.r_sep1 = y.r;
            out.v_sep1 = y.v;
            out.alt_sep1 = env_.altitude(t, y.r);
            sep1_ = true;
          } else {
            out.t_sep2 = t;
          }
          y.prop[stage_] = std::max(0.0, y.prop[stage_]);
          separate(t, y);
          engine_on_ = false;
          seg_ = Seg::StageCoast;
          seg_end_ = t + c_.guidance.stage_coast;
        } else {
          engine_on_ = false;
          seg_ = Seg::Done;
          out.fail = "last stage propellant depleted";
        }
      } else if (seg_ == Seg::StageCoast && t >= seg_end_ - 1e-9) {
        seg_ = Seg::Burn;
        engine_on_ = true;
        if (stage_ == 1) {
          out.t_ign2 = t;
          out.q_ign2 = nav(t, y, true).q_inf;
        } else {
          out.t_ign3 = t;
        }
      }
      if (law_ == Law::Kick && t >= t_kick_end - 1e-9) {
        law_ = Law::Hold;
        out.t_kick_end = t;
      }
    }
    if (c_.record_states) out.states.push_back({t, y.r, y.v, mass(y), stage_});
    // checks
    if (env_.has_atmosphere() && (fairing_ || stage_ == 0)) {
      const AtmosphereState a = env_.atmosphere(t, y.r);
      const Vec3 vair = y.v - cross(Vec3{0, 0, c::OMEGA_EARTH}, y.r);
      const double q = 0.5 * a.rho * dot(vair, vair);
      if (q > out.q_max) out.q_max = q, out.t_q_max = t;
    }
    if (!std::isfinite(y.r.x + y.r.y + y.r.z + y.v.x + y.v.y + y.v.z)) {
      out.fail = "state not finite";
      break;
    }
    if (t > 5.0 && env_.altitude(t, y.r) < 0) {
      out.fail = "ground";
      break;
    }
    if (mass(y) < 0.5 * (v.stages[last].dry_mass + v.payload_mass)) {
      out.fail = "mass below half of (last-stage dry + payload)";
      break;
    }
    if (seg_ == Seg::Done) break;
    if (t >= c_.t_max) {
      out.fail = "t_max";
      break;
    }
  }
  if (out.fail.empty() && g_.stats().failures > 0) out.fail = "PEG convergence failure";
  if (out.fail.empty() && !g_.stats().coast_ok) out.fail = "apogee not found";
  if (out.fail.empty() && !g_.stats().monotonic) out.fail = "cutoff condition decreased while armed";
  if (out.fail.empty() && g_.stats().cutoff_late) out.fail = "cutoff late";
  out.ok = out.fail.empty() && seg_ == Seg::Done && out.t_cut1 > 0 && (!g_.two_burn() || out.t_cut2 > 0);
  if (out.fail.empty() && !out.ok) out.fail = "planned events missing";
  out.remaining_last = y.prop[last];
  {
    const int cut = g_.stats().cut_stage1 >= 0 ? g_.stats().cut_stage1 : last;
    out.remaining = 0;
    for (int k = cut; k <= last; ++k) out.remaining += y.prop[k];
  }
  if (c_.record_states && (out.states.empty() || out.states.back().t != t))
    out.states.push_back({t, y.r, y.v, mass(y), stage_});
  out.t_end = t;
  out.r_end = y.r;
  out.v_end = y.v;
  out.mass_end = mass(y);
  for (int k = 0; k < v.n_stages(); ++k)
    burned_ += burn_time_[k] * v.stages[k].thrust_vac / (v.stages[k].isp_vac * kG0);
  out.mass_check = out.mass_end - (m_initial - burned_ - dropped_);
  out.gs = g_.stats();
  (void)h_lo_radius;
  out.cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - clk0).count();
  return out;
}
}  // namespace

LaunchInfo launch_info(const PlanConfig& c, const Environment& env) {
  LaunchInfo li;
  const Vec3 rs = env.site_position(0.0, 0.0);
  li.r_site = norm(rs);
  li.phi_c = std::asin(rs.z / li.r_site);
  const Guidance g(c.guidance, c.vehicle, env);
  li.v_t = g.v_d1();
  const LaunchDirection d = launch_direction(li.phi_c, c.guidance.target.inc, li.v_t, li.r_site, c.south);
  li.sigma_i = d.sigma_inertial;
  li.psi = d.psi;
  return li;
}

PlanFlight fly_plan(const PlanConfig& c, const Environment& env, const PlanStart* start) {
  Sim s(c, env);
  return s.run(start);
}

PlanResult plan_mission(const PlanConfig& c0, const Environment& env, const SearchSettings& ss,
                        const PlanProgress& progress, const std::atomic<bool>* cancel) {
  const auto clk0 = std::chrono::steady_clock::now();
  PlanResult res;
  PlanConfig c = c0;
  const LaunchInfo li = launch_info(c, env);
  if (std::isnan(c.psi)) c.psi = li.psi;
  res.psi = c.psi;
  c.record_table = false;
  const double deg = kPi / 180.0;
  // cancel / progress (optional): read before, reported after each planner flight
  auto stop = [&] {
    if (!res.cancelled && cancel && cancel->load(std::memory_order_relaxed)) res.cancelled = true;
    return res.cancelled;
  };
  auto flown = [&] {
    if (progress) progress(res.flights);
  };
  auto cancelled_result = [&] {
    res.ok = false;
    res.fail = "cancelled";
    res.cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - clk0).count();
    return res;
  };
  auto J = [&](double th_deg, std::vector<SearchPoint>* log) {
    if (stop()) return -1e30;
    PlanConfig cc = c;
    cc.theta_k = th_deg * deg;
    const PlanFlight f = fly_plan(cc, env);
    ++res.flights;
    flown();
    if (log) log->push_back({th_deg, f.remaining, f.ok, f.fail});
    return f.ok ? f.remaining : -1e30;  // failure: outside the interval (SPEC 3.5)
  };
  // coarse scan on the grid scan_lo, scan_lo + step, ... (built by the same accumulation as before)
  std::vector<double> grid;
  for (double th = ss.scan_lo_deg; th <= ss.scan_hi_deg + 1e-9; th += ss.scan_step_deg) grid.push_back(th);
  std::vector<double> val(grid.size(), 0.0);
  std::vector<bool> done(grid.size(), false);
  auto eval = [&](std::size_t k) {
    if (!done[k]) val[k] = J(grid[k], &res.scan), done[k] = true;
  };
  std::size_t lo = 0, hi = grid.size() - 1;
  if (ss.adaptive) {
    while (lo < hi && grid[lo] < ss.start_lo_deg - 1e-9) ++lo;
    while (hi > lo && grid[hi] > ss.start_hi_deg + 1e-9) --hi;
  }
  for (;;) {
    for (std::size_t k = lo; k <= hi; ++k) eval(k);
    if (res.cancelled) return cancelled_result();
    std::size_t kb = lo;
    for (std::size_t k = lo; k <= hi; ++k)
      if (val[k] > val[kb]) kb = k;
    const bool none = !(val[kb] > -1e29);
    bool grew = false;
    if ((none || kb == lo) && lo > 0) --lo, grew = true;
    if ((none || kb == hi) && hi + 1 < grid.size()) ++hi, grew = true;
    if (!grew) break;
  }
  // best over the evaluated points, first maximum in grid order (as the full scan)
  double best = -1e30, best_th = -1;
  for (std::size_t k = 0; k < grid.size(); ++k)
    if (done[k] && val[k] > best) best = val[k], best_th = grid[k];
  if (best_th < 0) {
    res.fail = "no successful theta_k in the scan";
    res.cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - clk0).count();
    return res;
  }
  // Brent maximisation on [best - step, best + step] (failures count as -1e30)
  {
    double a = best_th - ss.scan_step_deg, b = best_th + ss.scan_step_deg;
    if (a < 0.05) a = 0.05;
    const double cg = 0.3819660112501051;
    double x = best_th, w = x, vv = x, fx = -best, fw = fx, fv = fx;
    double d = 0, e = 0;
    for (int it = 0; it < 60; ++it) {
      const double xm = 0.5 * (a + b), tol1 = ss.tol_deg, tol2 = 2 * tol1;
      if (std::fabs(x - xm) <= tol2 - 0.5 * (b - a)) break;
      bool golden = true;
      if (std::fabs(e) > tol1) {
        double r = (x - w) * (fx - fv), q = (x - vv) * (fx - fw), p = (x - vv) * q - (x - w) * r;
        q = 2 * (q - r);
        if (q > 0) p = -p;
        q = std::fabs(q);
        const double etemp = e;
        e = d;
        if (!(std::fabs(p) >= std::fabs(0.5 * q * etemp) || p <= q * (a - x) || p >= q * (b - x))) {
          d = p / q;
          const double u = x + d;
          if (u - a < tol2 || b - u < tol2) d = xm >= x ? tol1 : -tol1;
          golden = false;
        }
      }
      if (golden) {
        e = x >= xm ? a - x : b - x;
        d = cg * e;
      }
      const double u = std::fabs(d) >= tol1 ? x + d : x + (d > 0 ? tol1 : -tol1);
      const double fu = -J(u, &res.search);
      if (res.cancelled) return cancelled_result();
      if (fu <= fx) {
        if (u >= x) a = x; else b = x;
        vv = w, fv = fw, w = x, fw = fx, x = u, fx = fu;
      } else {
        if (u < x) a = u; else b = u;
        if (fu <= fw || w == x) {
          vv = w, fv = fw, w = u, fw = fu;
        } else if (fu <= fv || vv == x || vv == w) {
          vv = u, fv = fu;
        }
      }
    }
    res.theta_k = x * deg;
  }
  // transfer-apogee bias (SPEC 6.2, S10): fixed-point iterations on the final radius
  c.theta_k = res.theta_k;
  PlanConfig cb = c;
  const double r_lo = kRref + c.guidance.target.h_lo();
  const Guidance probe(c.guidance, c.vehicle, env);
  if (probe.two_burn()) {
    for (int k = 0; k < ss.bias_iterations; ++k) {
      if (stop()) return cancelled_result();
      const PlanFlight f = fly_plan(cb, env);
      ++res.flights;
      flown();
      if (!f.ok) break;
      const double err = norm(f.r_end) - r_lo;
      res.bias_steps.push_back(err);
      cb.guidance.apogee_bias -= err;
    }
  }
  res.apogee_bias = cb.guidance.apogee_bias;
  cb.record_table = true;
  if (stop()) return cancelled_result();
  res.best = fly_plan(cb, env);
  ++res.flights;
  flown();
  if (probe.two_burn()) res.bias_steps.push_back(norm(res.best.r_end) - r_lo);
  res.ok = res.best.ok;
  if (!res.ok) res.fail = "final planner flight: " + res.best.fail;
  res.cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - clk0).count();
  return res;
}

}  // namespace fts::d4
