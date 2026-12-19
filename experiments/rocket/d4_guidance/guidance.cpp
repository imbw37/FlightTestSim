#include "guidance.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "azimuth.hpp"
#include "fts/dop853.hpp"

namespace fts::d4 {

namespace {
constexpr double kG0 = 9.80665;
}

double Target::a_star() const {
  if (!elliptic) return kRref + h_c;
  return 0.5 * ((kRref + h_p) + (kRref + h_a));
}
double Target::e_star() const {
  if (!elliptic) return 0.0;
  const double rp = kRref + h_p, ra = kRref + h_a;
  return (ra - rp) / (ra + rp);
}

const char* phase_name(GuidePhase p) {
  switch (p) {
    case GuidePhase::Waiting: return "waiting";
    case GuidePhase::PreIterated: return "pre-iterated";
    case GuidePhase::Burn1: return "burn 1";
    case GuidePhase::Frozen1: return "burn 1 frozen";
    case GuidePhase::Coast: return "coast";
    case GuidePhase::Burn2: return "burn 2";
    case GuidePhase::Frozen2: return "burn 2 frozen";
    case GuidePhase::Done: return "done";
  }
  return "?";
}

Guidance::Guidance(const GuidanceConfig& c, const fts::d3::VehicleSpec& v, const Environment& env)
    : c_(c), v_(v), env_(&env), peg_(c.peg) {
  for (int k = 0; k < v.n_stages(); ++k) {
    thrust_[k] = v.stages[k].thrust_vac;
    mdot_[k] = v.stages[k].thrust_vac / (v.stages[k].isp_vac * kG0);
  }
  final_stage_ = v.n_stages() - 1;
  peg_final_ = final_stage_;
  a_star_ = c.target.a_star();
  const double h_lo = c.target.h_lo();
  two_burn_ = h_lo > c.h_dir;
  if (!two_burn_) {  // SPEC 5.3: one burn into the perigee of the target
    r_d1_ = kRref + h_lo;
    v_d1_ = std::sqrt(kMu * (2.0 / r_d1_ - 1.0 / a_star_));
    f_target1_ = a_star_;
  } else {  // transfer ellipse: perigee R + H1, apogee R + h_lo + delta r_a
    r_d1_ = kRref + c.h1;
    const double ra = kRref + h_lo + c.apogee_bias;
    const double at = 0.5 * (r_d1_ + ra);
    v_d1_ = std::sqrt(kMu * (2.0 / r_d1_ - 1.0 / at));
    f_target1_ = ra;
  }
}

double Guidance::cutoff_value(const Vec3& r, const Vec3& v) const {
  const TwoBody tb = two_body(r, v);
  const bool first = phase_ == GuidePhase::Burn1 || phase_ == GuidePhase::Frozen1 ||
                     phase_ == GuidePhase::Waiting || phase_ == GuidePhase::PreIterated;
  if (two_burn_ && first) return tb.r_apo - f_target1_;  // two-body apoapsis radius
  return tb.a - a_star_;
}

int Guidance::cutoff_state(const Nav& n) {
  if (!n.engine_on) return 0;
  const bool first = phase_ == GuidePhase::Frozen1;
  const bool second = phase_ == GuidePhase::Burn2 || phase_ == GuidePhase::Frozen2;
  if (!first && !second) return 0;
  // [가정] (rule after the phase-1b review): the armed first-burn cutoff applies to whichever stage
  // burns; a cut on a stage before the PEG's final one is a reduction in fact. The second burn
  // is on the stage that remained after the first cut.
  if (second && n.stage != final_stage_) return 0;
  const int burn = first ? 1 : 2;
  armed_stage_ = n.stage;
  if (armed_ == burn) return 1;
  // first burn of two: the apoapsis-radius condition only with a > |r| (speed above circular, S22)
  if (first && two_burn_) {
    const TwoBody tb = two_body(n.r, n.v);
    if (!(tb.a > norm(n.r))) return 0;
  }
  armed_ = burn;
  if (first) st_.t_armed1 = n.t;
  if (cutoff_value(n.r, n.v) >= 0) {  // already past the target: cut here, a failure (SPEC 6.1)
    st_.cutoff_late = true;
    char b[160];
    std::snprintf(b, sizeof b, "cutoff late: condition already past its target when armed at t %.3f s (burn %d)",
                  n.t, burn);
    st_.notes.push_back(b);
    return 2;
  }
  return 1;
}

void Guidance::note_cutoff_step(double f0, double f1, double t) {
  if (!(f1 >= f0)) {
    if (st_.monotonic) {
      char b[200];
      std::snprintf(b, sizeof b, "cutoff condition decreased at t %.3f s (%s): %.6f -> %.6f m", t,
                    phase_name(phase_), f0, f1);
      st_.notes.push_back(b);
    }
    st_.monotonic = false;
    ++st_.decreases;
    st_.t_last_decrease = t;
    st_.f_last_decrease = f0;
  }
}

bool Guidance::peg_active() const {
  return phase_ == GuidePhase::Burn1 || phase_ == GuidePhase::Frozen1 || phase_ == GuidePhase::Coast ||
         phase_ == GuidePhase::Burn2 || phase_ == GuidePhase::Frozen2 || phase_ == GuidePhase::Done;
}

Vec3 Guidance::direction(double t) const {
  if (phase_ == GuidePhase::Coast) return dir2_;
  return peg_.direction(t);
}

double Guidance::next_event_time() const {
  // next call, and the freeze time (predicted cutoff of the last call - T_freeze)
  if (phase_ == GuidePhase::Burn1 || phase_ == GuidePhase::Burn2) return std::min(next_call_, t_pred_ - c_.t_freeze);
  return 1e300;
}

void Guidance::choose_plane(const Vec3& r, const Vec3& v) {
  bool ok = true;
  const Vec3 n = plane_normal(r, c_.target.inc, cross(r, v), &ok);
  if (!ok) st_.notes.push_back("no plane with the target inclination through the position; closest used");
  i_y_ = -1.0 * n;
  plane_set_ = true;
}

std::vector<Phase> Guidance::phases_burn1(const Nav& n) const {
  std::vector<Phase> ph;
  double m = n.mass;
  if (n.stage_coast && n.coast_end > n.t) ph.push_back({false, 0, 0, 0, n.coast_end - n.t, -1});
  for (int s = n.stage; s <= final_stage_; ++s) {
    Phase b{true, thrust_[s], mdot_[s], m, 0.0, s};
    if (s < final_stage_) {
      const double prop = s == n.stage ? n.prop[s] : v_.stages[s].prop_mass;
      b.length = prop / mdot_[s];
      ph.push_back(b);
      m -= prop + v_.stages[s].dry_mass;
      // SPEC 5.2 revision 1 (S20): later stages with their ignition mass without the fairing
      if (s == n.stage && n.fairing) m -= v_.fairing_mass;
      ph.push_back({false, 0, 0, 0, c_.stage_coast, -1});
    } else {
      ph.push_back(b);
    }
  }
  // variant: the PEG knows the planned fairing separation (mass step inside a burn, SPEC 5.2)
  // (only inside the burn of the current stage: later stages are already without the fairing)
  if (c_.fairing_known && n.fairing && c_.t_fairing_plan > n.t) {
    const double tf = c_.t_fairing_plan - n.t, dm = v_.fairing_mass;
    double T = 0;
    for (std::size_t k = 0; k < ph.size(); ++k) {
      const bool last = k + 1 == ph.size();
      const double len = last ? 1e300 : ph[k].length;
      if (ph[k].burn) {
        if (tf > T && tf < T + len) {
          Phase a = ph[k], b = ph[k];
          a.length = tf - T;
          b.m0 = a.m0 - a.mdot * a.length - dm;
          b.length = last ? 0.0 : len - a.length;
          ph[k] = a;
          ph.insert(ph.begin() + static_cast<long>(k) + 1, b);
        }
        break;  // the first burn phase is the current stage
      }
      T += ph[k].length;
    }
  }
  return ph;
}

std::vector<Phase> Guidance::phases_final(const Nav& n) const {
  return {Phase{true, thrust_[n.stage], mdot_[n.stage], n.mass, 0.0, n.stage}};
}

PegTarget Guidance::target_burn1() const {
  PegTarget tg;
  tg.form = PegForm::Standard;
  tg.r_d = r_d1_;
  tg.v_d = v_d1_;
  tg.gamma_d = 0;
  tg.i_y = i_y_;
  return tg;
}

void Guidance::do_call(const Nav& n, int max_iter, bool pre) {
  const Vec3 g = env_->gravity(n.t, n.r);
  Vec3 dv{0, 0, 0};
  if (have_prev_) dv = n.v - v_prev_ - (0.5 * (n.t - t_prev_)) * (g + g_prev_);
  const bool second = phase_ == GuidePhase::Coast || phase_ == GuidePhase::Burn2;
  PegTarget tg;
  std::vector<Phase> ph;
  if (second) {
    tg.form = PegForm::VelocityOnly;
    tg.a_star = a_star_;
    tg.gamma_d = 0;
    tg.i_y = i_y_;
    ph = phases_final(n);
  } else {
    tg = target_burn1();
    ph = phases_burn1(n);
  }
  const double tgo_expected = peg_.initialized() ? peg_.tgo() - (n.t - t_prev_) : -1;
  PegCall c = peg_.call(n.t, n.r, n.v, ph, tg, max_iter, dv);
  c.stage = n.stage;
  c.burning = n.engine_on;
  st_.log.push_back(c);
  ++st_.calls;
  st_.max_rho = std::max(st_.max_rho, c.rho);
  if (!(c.rho == c.rho)) st_.max_rho = c.rho;  // keep a NaN
  if (!c.converged) {
    ++st_.flags;
    st_.max_rho_flag = (c.rho != c.rho || st_.max_rho_flag != st_.max_rho_flag) ? std::nan("")
                                                                                 : std::max(st_.max_rho_flag, c.rho);
  }
  if (c.failed) ++st_.failures;
  if (pre && !second) {
    st_.pre_iterations = c.iterations;
    st_.pre_converged = c.converged;
  }
  if (!second) {
    if (c.converged && st_.t_cut_pred_first < 0) st_.t_cut_pred_first = n.t + c.tgo;
    if (phase_ == GuidePhase::Burn1) {
      st_.t_cut_pred_min = std::min(st_.t_cut_pred_min, n.t + c.tgo);
      st_.t_cut_pred_max = std::max(st_.t_cut_pred_max, n.t + c.tgo);
      st_.max_cmd_rate = std::max(st_.max_cmd_rate, c.lambda_dot);
      if (tgo_expected >= 0) st_.max_tgo_increase = std::max(st_.max_tgo_increase, c.tgo - tgo_expected);
    }
  }
  if (!second) {
    // SPEC 5.2 revision 1 (S21): the reduction is the result of the call's last pass; the
    // next call starts again from all remaining stages; fixed only by an actual cut
    if (c.final_stage >= 0 && c.final_stage < final_stage_) ++st_.calls_reduced;
    if (c.held) ++st_.calls_held;
    if (c.final_stage >= 0) peg_final_ = c.final_stage;
  }
  t_pred_ = n.t + c.tgo;
  t_prev_ = n.t;
  v_prev_ = n.v;
  g_prev_ = g;
  have_prev_ = true;
}

void Guidance::update(const Nav& n) {
  switch (phase_) {
    case GuidePhase::Waiting:
      if (n.stage >= c_.peg_start_stage && (n.stage_coast || n.engine_on)) {
        // pre-iteration (SPEC 5.1, R§1.6 step 0): during the coast before the start stage,
        // with the coast remainder as the first phase
        choose_plane(n.r, n.v);
        do_call(n, c_.n_pre, true);
        phase_ = GuidePhase::PreIterated;
      }
      if (phase_ != GuidePhase::PreIterated || !n.engine_on) break;
      [[fallthrough]];
    case GuidePhase::PreIterated:
      if (n.engine_on && n.stage >= c_.peg_start_stage && t_ign_start_ < 0) t_ign_start_ = n.t;
      if (n.engine_on && n.stage >= c_.peg_start_stage && n.q_inf < c_.q_peg) {
        st_.t_start = n.t;
        st_.q_start = n.q_inf;
        st_.alt_start = env_->altitude(n.t, n.r);
        // a start later than the ignition (q above q_PEG) iterates again to convergence (SPEC 5.1 rev. 1)
        const bool late = n.t > t_ign_start_ + 1e-9;
        phase_ = GuidePhase::Burn1;
        do_call(n, late ? c_.n_pre : c_.n_it, false);
        next_call_ = n.t + c_.t_g;
        freeze_check(n);
      }
      break;
    case GuidePhase::Burn1:
    case GuidePhase::Burn2:
      // SPEC 6.1 revision 1: t_go = predicted cutoff time of the last call - now, every frame
      freeze_check(n);
      if ((phase_ == GuidePhase::Burn1 || phase_ == GuidePhase::Burn2) && n.t >= next_call_ - 1e-9) {
        do_call(n, c_.n_it, false);
        while (next_call_ <= n.t + 1e-9) next_call_ += c_.t_g;
        freeze_check(n);
      }
      break;
    case GuidePhase::Coast:
      if (n.engine_on) {  // re-ignition: t_pred_ is the pre-ignition solution's cutoff
        phase_ = GuidePhase::Burn2;
        next_call_ = t_ig_ + c_.t_g;
        freeze_check(n);  // a burn shorter than T_freeze flies the pre-ignition solution
      }
      break;
    default:
      break;
  }
}

void Guidance::freeze_check(const Nav& n) {
  const double tgo = t_pred_ - n.t;
  if (!(tgo <= c_.t_freeze)) return;
  if (phase_ == GuidePhase::Burn1) {
    phase_ = GuidePhase::Frozen1;
    st_.t_freeze1 = n.t;
    st_.tgo_freeze1 = tgo;
  } else if (phase_ == GuidePhase::Burn2) {
    phase_ = GuidePhase::Frozen2;
    st_.t_freeze2 = n.t;
    st_.tgo_freeze2 = tgo;
  }
}

void Guidance::propagate(double t0, Vec3* r, Vec3* v, double t1) const {
  if (t1 == t0) return;
  double y[6] = {r->x, r->y, r->z, v->x, v->y, v->z};
  const Environment* env = env_;
  auto f = [env](double t, const double* s, double* d) {
    const Vec3 g = env->gravity(t, {s[0], s[1], s[2]});
    d[0] = s[3];
    d[1] = s[4];
    d[2] = s[5];
    d[3] = g.x;
    d[4] = g.y;
    d[5] = g.z;
  };
  double h = std::min(10.0, std::fabs(t1 - t0));
  fts::Dop853Stats stats;
  fts::dop853_integrate(f, t0, y, t1, c_.coast_rtol, h, [](double, const double*) { return true; }, stats);
  *r = {y[0], y[1], y[2]};
  *v = {y[3], y[4], y[5]};
}

bool Guidance::find_apogee(double t0, const Vec3& r0, const Vec3& v0, double* t_apo, Vec3* r_apo,
                           Vec3* v_apo) const {
  const TwoBody tb = two_body(r0, v0);
  if (!(tb.a > 0) || !(tb.e < 1)) return false;
  const double period = 2.0 * std::numbers::pi * std::sqrt(tb.a * tb.a * tb.a / kMu);
  const double gate = t0 + 0.25 * period;  // [가정] skip r.v sign changes near the cutoff
  const Environment* env = env_;
  auto f = [env](double t, const double* s, double* d) {
    const Vec3 g = env->gravity(t, {s[0], s[1], s[2]});
    d[0] = s[3];
    d[1] = s[4];
    d[2] = s[5];
    d[3] = g.x;
    d[4] = g.y;
    d[5] = g.z;
  };
  double y[6] = {r0.x, r0.y, r0.z, v0.x, v0.y, v0.z};
  double prev[6], tprev = t0;
  std::copy(y, y + 6, prev);
  bool found = false;
  auto rv = [](const double* s) { return s[0] * s[3] + s[1] * s[4] + s[2] * s[5]; };
  auto cb = [&](double t, const double* s) {
    if (t > gate && rv(prev) > 0 && rv(s) <= 0) {
      found = true;
      return false;
    }
    std::copy(s, s + 6, prev);
    tprev = t;
    return true;
  };
  double h = 10.0;
  fts::Dop853Stats stats;
  const double t_end = fts::dop853_integrate(f, t0, y, t0 + 1.5 * period, c_.coast_rtol, h, cb, stats);
  if (!found) return false;
  // root of r.v between (tprev, prev) and (t_end, y): Illinois on the time
  double ta = tprev, tb_ = t_end, fa = rv(prev), fb = rv(y);
  double best_t = tb_;
  double s[6];
  auto eval = [&](double tt) {
    std::copy(prev, prev + 6, s);
    double hh = std::min(10.0, tt - tprev);
    fts::Dop853Stats st2;
    if (tt > tprev) fts::dop853_integrate(f, tprev, s, tt, c_.coast_rtol, hh, [](double, const double*) { return true; }, st2);
    return rv(s);
  };
  int side = 0;
  for (int it = 0; it < 100 && tb_ - ta > 1e-9; ++it) {
    const double tm = (ta * fb - tb_ * fa) / (fb - fa);
    const double fm = eval(tm);
    best_t = tm;
    if (fm == 0) break;
    if ((fm > 0) == (fa > 0)) {
      ta = tm;
      fa = fm;
      if (side == -1) fb *= 0.5;
      side = -1;
    } else {
      tb_ = tm;
      fb = fm;
      if (side == 1) fa *= 0.5;
      side = 1;
    }
  }
  eval(best_t);
  *t_apo = best_t;
  *r_apo = {s[0], s[1], s[2]};
  *v_apo = {s[3], s[4], s[5]};
  return true;
}

double Guidance::after_cutoff(const Nav& n) {
  const bool first = phase_ == GuidePhase::Burn1 || phase_ == GuidePhase::Frozen1;
  if (first) {
    st_.t_cut1 = n.t;
    st_.cut_stage1 = armed_stage_;  // the stage that burned at the cut
    if (armed_stage_ < final_stage_) {
      ++st_.reductions;
      st_.notes.push_back("stage reduction: the guidance cut stage " + std::to_string(armed_stage_ + 1));
    }
    // fixed from now on: the next burn (if any) is on the stage that remains (SPEC 5.2 rev. 1)
    final_stage_ = n.stage;
  } else {
    st_.t_cut2 = n.t;
  }
  if (!two_burn_ || !first) {
    phase_ = GuidePhase::Done;
    return -1;
  }
  double t_apo;
  Vec3 r_apo, v_apo;
  if (!find_apogee(n.t, n.r, n.v, &t_apo, &r_apo, &v_apo)) {
    st_.coast_ok = false;
    st_.notes.push_back("apogee not found after the first cutoff");
    phase_ = GuidePhase::Done;
    return -1;
  }
  st_.t_apo_pred = t_apo;
  st_.r_apo_pred = norm(r_apo);
  const double v_need = std::sqrt(kMu * (2.0 / norm(r_apo) - 1.0 / a_star_));
  st_.dv2 = v_need - norm(v_apo);
  const int s = n.stage;
  const Phase b{true, thrust_[s], mdot_[s], n.mass, 0.0, s};
  if (!(st_.dv2 > 0)) {
    st_.notes.push_back("second-burn delta-v <= 0: no second burn");
    phase_ = GuidePhase::Done;
    return -1;
  }
  st_.tb2 = burn_time(b, st_.dv2);
  t_ig_ = t_apo - 0.5 * st_.tb2;  // [가정] burn centred on the apogee (S9)
  st_.t_ig = t_ig_;
  r_ig_ = n.r;
  v_ig_ = n.v;
  propagate(n.t, &r_ig_, &v_ig_, t_ig_);
  // pre-ignition PEG solution at the predicted ignition state (SPEC 6.2)
  phase_ = GuidePhase::Coast;
  choose_plane(r_ig_, v_ig_);
  peg_.reset();
  have_prev_ = false;
  Nav ni = n;
  ni.t = t_ig_;
  ni.r = r_ig_;
  ni.v = v_ig_;
  do_call(ni, c_.n_pre, true);
  st_.pre2_iterations = st_.log.back().iterations;
  st_.pre2_converged = st_.log.back().converged;
  dir2_ = peg_.direction(t_ig_);
  return t_ig_;
}

}  // namespace fts::d4
