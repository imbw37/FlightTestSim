#include "guided_flight.hpp"

#include <algorithm>
#include <cmath>

#include "fts/constants.hpp"

namespace fts::d4 {

namespace {
constexpr double kG0 = 9.80665;
}

GuidedFlight::GuidedFlight(const GuidanceConfig& gc, const fts::d3::VehicleSpec& v, const Environment& env,
                           const std::vector<TableSample>& table, double h_coast)
    : g_(gc, v, env), v_(v), env_(&env), table_(table), h_coast_(h_coast) {}

double GuidedFlight::mass(const fts::d3::Configuration& c, const fts::d3::PropArray& prop) const {
  double m = v_.payload_mass + (c.fairing ? v_.fairing_mass : 0.0);
  for (int k = c.bottom; k < v_.n_stages(); ++k) m += v_.stages[k].dry_mass + prop[k];
  return m;
}

Vec3 GuidedFlight::table_direction(double t) const {
  if (table_.empty()) return {0, 0, 1};
  if (t <= table_.front().t) return table_.front().u;
  if (t >= table_.back().t) return table_.back().u;
  const double dt = table_[1].t - table_[0].t;
  std::size_t k = static_cast<std::size_t>((t - table_.front().t) / dt);
  if (k + 1 >= table_.size()) k = table_.size() - 2;
  while (k > 0 && table_[k].t > t) --k;
  while (k + 2 < table_.size() && table_[k + 1].t < t) ++k;
  const double w = (t - table_[k].t) / (table_[k + 1].t - table_[k].t);
  return normalized((1.0 - w) * table_[k].u + w * table_[k + 1].u);
}

Nav GuidedFlight::nav(const Flight& f, const State& y, bool need_q) const {
  Nav n;
  n.t = y.t;
  n.r = y.r;
  n.v = y.v;
  n.mass = mass(f.configuration(), y.prop);
  n.stage = f.configuration().bottom;
  n.fairing = f.configuration().fairing;
  n.engine_on = f.engine_on();
  n.stage_coast = f.in_stage_coast();
  n.coast_end = f.segment_end();
  for (int k = 0; k < 3; ++k) n.prop[k] = y.prop[k];
  if (need_q) {
    const AtmosphereState a = env_->atmosphere(y.t, y.r);
    const Vec3 vair = y.v - cross(Vec3{0, 0, c::OMEGA_EARTH}, y.r);
    n.q_inf = 0.5 * a.rho * dot(vair, vair);
  }
  return n;
}

void GuidedFlight::bookkeeping(const Flight& f) {
  const State& y = f.state();
  const fts::d3::Configuration& c = f.configuration();
  if (!have_last_) {
    st_.m0 = mass(c, y.prop);
  } else {
    if (engine_last_) {
      const fts::d3::StageSpec& s = v_.stages[burn_stage_last_];
      st_.burned += s.thrust_vac / (s.isp_vac * kG0) * (y.t - t_last_);
    }
    for (int k = stage_last_; k < c.bottom; ++k) {
      st_.dropped += v_.stages[k].dry_mass;
      if (cut_sep_pending_) st_.dropped += cut_prop_;
      cut_sep_pending_ = false;
    }
    if (fairing_last_ && !c.fairing) st_.dropped += v_.fairing_mass;
  }
  have_last_ = true;
  t_last_ = y.t;
  engine_last_ = f.engine_on();
  burn_stage_last_ = c.bottom;
  stage_last_ = c.bottom;
  fairing_last_ = c.fairing;
}

void GuidedFlight::finish(const Flight& f) {
  bookkeeping(f);
  const auto& ev = f.events();
  for (const auto& e : ev)
    if (e.what == "final shutdown" && g_.phase() != GuidePhase::Done) st_.depleted = true;
}

fts::d3::Quat GuidedFlight::raw_command(const Flight& f) {
  bookkeeping(f);
  const State& y = f.state();
  const bool was_active = g_.peg_active();
  // applied command vs table (V6): the applied command of the last frame start
  if (!was_active && table_last_valid_) {
    const Vec3 ax = fts::d3::rotate(f.command().command(), {1, 0, 0});
    st_.max_table_cmd_diff =
        std::max(st_.max_table_cmd_diff, std::acos(std::clamp(dot(ax, table_last_), -1.0, 1.0)));
  }
  const bool relevant = f.configuration().bottom >= g_.config().peg_start_stage || was_active;
  if (relevant) g_.update(nav(f, y, !was_active));
  Vec3 dir;
  if (g_.peg_active()) {
    dir = g_.direction(y.t);
    // coast attitude variant (GuidanceConfig::coast_align): nose along the inertial velocity
    const double lead = g_.config().coast_align;
    if (g_.phase() == GuidePhase::Coast && lead >= 0 && y.t < g_.stats().t_ig - lead) dir = y.v;
    if (!was_active) {
      st_.t_peg_start = y.t;
      const Vec3 ax = fts::d3::rotate(f.command().command(), {1, 0, 0});
      st_.ang_prog_peg = std::acos(std::clamp(dot(ax, normalized(dir)), -1.0, 1.0));
    }
    if (g_.phase() == GuidePhase::Burn1 || g_.phase() == GuidePhase::Frozen1)
      st_.max_cmd_rate_peg = std::max(st_.max_cmd_rate_peg, norm(f.command().rate()));
    table_last_valid_ = false;
  } else {
    dir = table_direction(y.t);
    table_last_ = dir;
    table_last_valid_ = true;
  }
  if (f.in_guided_coast()) {
    ++st_.frames_coast;
    st_.max_err_coast = std::max(st_.max_err_coast, f.attitude_error_now());
  } else if (was_gcoast_ && f.engine_on() && st_.t_reign < 0) {
    st_.t_reign = y.t;
    st_.r_reign = y.r;
    st_.v_reign = y.v;
    st_.q_reign = y.q;
  }
  was_gcoast_ = f.in_guided_coast();
  return f.command().from_direction(dir);
}

double GuidedFlight::coast_frame_length(const Flight& f) {
  const double dt = f.config().control_dt;
  if (!(h_coast_ > dt)) return dt;
  const double t = f.state().t, t_fine = g_.stats().t_ig - 5.0;  // S11: 1 ms from 5 s before
  if (t_fine - t <= dt) return dt;
  return std::min(h_coast_, t_fine - t);
}

bool GuidedFlight::cutoff(const Flight& f, const State& y0, const State& y1, double len, State* y_cut) {
  Nav n0 = nav(f, y0, false);
  n0.engine_on = true;
  const int arm = g_.cutoff_state(n0);
  if (arm == 0) return false;
  const double f0 = g_.cutoff_value(y0.r, y0.v), f1 = g_.cutoff_value(y1.r, y1.v);
  const bool first = g_.phase() == GuidePhase::Frozen1 || g_.phase() == GuidePhase::Burn1;
  if (arm == 2) {  // already past the target when armed: cut at the frame start (late, a failure)
    *y_cut = y0;
    if (first) {
      st_.f_resid1 = std::fabs(f0), st_.cut_len1 = 0, st_.r_cut1 = y0.r, st_.v_cut1 = y0.v;
      st_.cut_stage1 = f.configuration().bottom;
      st_.cut_prop1 = y0.prop[st_.cut_stage1];
    }
    else st_.f_resid2 = std::fabs(f0), st_.cut_len2 = 0, st_.r_cut2 = y0.r, st_.v_cut2 = y0.v;
    cut_prop_ = y0.prop[f.configuration().bottom];
    cut_sep_pending_ = true;
    return true;
  }
  g_.note_cutoff_step(f0, f1, y0.t);
  if (!(f1 >= 0)) return false;
  // Illinois on the frame length (S8: |f - target| <= cutoff_tol)
  const double tol = g_.config().cutoff_tol;
  double a = 0, b = len, fa = f0, fb = f1, ell = len, fm = f1;
  State ys = y1;
  int side = 0;
  for (int it = 0; it < 200; ++it) {
    ell = (a * fb - b * fa) / (fb - fa);
    ys = f.integrate(y0, ell);
    fm = g_.cutoff_value(ys.r, ys.v);
    if (std::fabs(fm) <= tol) break;
    if (fm < 0) {
      a = ell;
      fa = fm;
      if (side == -1) fb *= 0.5;
      side = -1;
    } else {
      b = ell;
      fb = fm;
      if (side == 1) fa *= 0.5;
      side = 1;
    }
    if (b - a < 1e-15) break;
  }
  *y_cut = ys;
  y_cut->t = y0.t + ell;
  if (first) {
    st_.f_resid1 = std::fabs(fm), st_.cut_len1 = ell, st_.r_cut1 = ys.r, st_.v_cut1 = ys.v;
    st_.cut_stage1 = f.configuration().bottom;
    st_.cut_prop1 = ys.prop[st_.cut_stage1];
  }
  else st_.f_resid2 = std::fabs(fm), st_.cut_len2 = ell, st_.r_cut2 = ys.r, st_.v_cut2 = ys.v;
  cut_prop_ = ys.prop[f.configuration().bottom];
  cut_sep_pending_ = true;
  return true;
}

double GuidedFlight::after_cutoff(const Flight& f) {
  if (f.configuration().bottom == stage_last_) cut_sep_pending_ = false;  // the cut stage stays attached
  return g_.after_cutoff(nav(f, f.state(), false));
}

}  // namespace fts::d4
