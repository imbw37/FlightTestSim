#include "peg.hpp"

#include <algorithm>
#include <cmath>

#include "environment.hpp"

namespace fts::d4 {

namespace {
Vec3 in_plane(const Vec3& x, const Vec3& iy) { return x - dot(x, iy) * iy; }
bool finite(const Vec3& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }
}  // namespace

Vec3 Peg::direction(double t) const { return normalized(lambda_ + lambda_dot_ * (t - t_lambda_)); }

bool Peg::gravity_arc(const Vec3& r, const Vec3& v, double tgo, Vec3* rc2, Vec3* vc2) const {
  if (s_.gravity == GravityPrediction::Kepler) return kepler_propagate(r, v, tgo, kMu, rc2, vc2);
  // numerical J2 (R§1.6 item 7): RK4, step <= j2_max_step, at least 4 steps
  const int n = std::max(4, static_cast<int>(std::ceil(tgo / s_.j2_max_step)));
  const double h = tgo / n;
  Vec3 x = r, u = v;
  auto g = [&](const Vec3& p) { return gravity_j2(p, kMu, s_.j2, s_.re_j2); };
  for (int k = 0; k < n; ++k) {
    const Vec3 k1r = u, k1v = g(x);
    const Vec3 k2r = u + 0.5 * h * k1v, k2v = g(x + 0.5 * h * k1r);
    const Vec3 k3r = u + 0.5 * h * k2v, k3v = g(x + 0.5 * h * k2r);
    const Vec3 k4r = u + h * k3v, k4v = g(x + h * k3r);
    x = x + (h / 6.0) * (k1r + 2.0 * k2r + 2.0 * k3r + k4r);
    u = u + (h / 6.0) * (k1v + 2.0 * k2v + 2.0 * k3v + k4v);
  }
  *rc2 = x;
  *vc2 = u;
  return true;
}

PegCall Peg::call(double t, const Vec3& r, const Vec3& v, const std::vector<Phase>& all_phases, const PegTarget& tg,
                  int max_iter, const Vec3& dv_sensed) {
  PegCall out;
  out.t = t;
  const Vec3 iy = tg.i_y;
  auto desired_velocity = [&](const Vec3& rd, double r_speed) {
    const Vec3 ix = normalized(rd), iz = cross(ix, iy);
    const double sp = tg.form == PegForm::Standard ? tg.v_d : std::sqrt(kMu * (2.0 / r_speed - 1.0 / tg.a_star));
    return sp * (std::sin(tg.gamma_d) * ix + std::cos(tg.gamma_d) * iz);
  };
  if (!init_) {  // R§1.6 step 0
    const Vec3 rpl = in_plane(r, iy);
    rd_ = tg.form == PegForm::Standard ? tg.r_d * normalized(rpl) : rpl;
    vgo_ = desired_velocity(rd_, norm(r)) - v;
    const double rn = norm(r);
    rgrav_ = (-0.5 * kMu / (rn * rn * rn)) * r;  // 1 s manoeuvre
    tgo_prev_ = 1.0;
    rbias_ = {0, 0, 0};
    init_ = true;
    tgo_ = 0;
  } else {
    vgo_ = vgo_ - dv_sensed;  // R§1.6 step 1
    tgo_ -= t - t_call_;      // t_go expected from the last call
  }
  t_call_ = t;
  bool kepler_failed = false;
  // [가정] (coordinator rule after the phase-1b review): if the reduction decision flips more
  // than once inside a call, the reduced list is held for the rest of the call
  int prev_drops = -1, flips = 0, last_reduced = 0;
  bool hold = false;
  int hold_drops = 0;
  for (int it = 0; it < max_iter; ++it) {
    std::vector<Phase> phases = all_phases;  // the reduction is decided again in every pass
    auto drop_final = [&] {
      phases.pop_back();
      while (!phases.empty() && !phases.back().burn) phases.pop_back();
    };
    int drops = 0;
    if (hold)
      for (int k = 0; k < hold_drops; ++k) drop_final(), ++drops;
    // step 2: t_go from the phases (the last one is the open-length final burn)
    auto fixed_dv = [&] {
      double s = 0;
      for (std::size_t k = 0; k + 1 < phases.size(); ++k)
        if (phases[k].burn) s += burn_dv(phases[k], phases[k].length);
      return s;
    };
    double Ln = norm(vgo_) - fixed_dv();
    for (;;) {  // R§1.3 (e): no burn left for the final phase -> one phase fewer
      int burns = 0;
      for (const Phase& p : phases) burns += p.burn ? 1 : 0;
      if (Ln > 0 || burns < 2) break;
      drop_final();
      ++drops;
      Ln = norm(vgo_) - fixed_dv();
    }
    if (!hold) {
      if (prev_drops >= 0 && (drops > 0) != (prev_drops > 0)) ++flips;
      if (drops > 0) last_reduced = drops;
      prev_drops = drops;
      if (flips >= 2 && last_reduced > 0) {
        hold = true;
        hold_drops = last_reduced;
        out.held = true;
      }
    }
    if (!(Ln > 0)) Ln = 1e-6;  // nothing to gain: a vanishing final burn
    phases.back().length = burn_time(phases.back(), Ln);
    out.final_stage = phases.back().stage;
    if (it == 0) out.first_pass_final_stage = out.final_stage;
    // step 3: thrust integrals
    const ThrustIntegrals I = thrust_integrals(phases);
    const double tgo = I.tgo;
    out.dtgo = tgo - tgo_;
    // step 4: lambda, r_go, lambda-dot
    rgrav_ = rgrav_ * ((tgo / tgo_prev_) * (tgo / tgo_prev_));
    const Vec3 lam = normalized(vgo_);
    Vec3 ldot{0, 0, 0}, rgo{0, 0, 0};
    if (tg.form == PegForm::Standard) {
      rgo = rd_ - (r + v * tgo + rgrav_);
      const Vec3 iz = normalized(cross(rd_, iy));
      const Vec3 rgoxy = rgo - dot(iz, rgo) * iz;
      const double rgoz = (I.S - dot(lam, rgoxy)) / dot(lam, iz);
      rgo = rgoxy + rgoz * iz + rbias_;
      ldot = (rgo - I.S * lam) / (I.Q - I.S * I.J / I.L);
    }
    // step 5, 6: steering and rotating-thrust correction
    const Vec3 iF = normalized(lam - (I.J / I.L) * ldot);
    const double phi = std::acos(std::clamp(dot(iF, lam), -1.0, 1.0));
    const double phid = -phi * I.L / I.J;
    Vec3 vthr = (I.L - 0.5 * I.L * phi * phi - I.J * phi * phid - 0.5 * I.H * phid * phid) * lam;
    Vec3 rthr = (I.S - 0.5 * I.S * phi * phi - I.Q * phi * phid - 0.5 * I.P * phid * phid) * lam;
    const double nld = norm(ldot);
    if (nld > 0) {
      const Vec3 uld = ldot / nld;
      vthr = vthr - (I.L * phi + I.J * phid) * uld;
      rthr = rthr - (I.S * phi + I.Q * phid) * uld;
    }
    const Vec3 vbias = vgo_ - vthr;
    rbias_ = tg.form == PegForm::Standard ? rgo - rthr : Vec3{0, 0, 0};
    // step 7: gravity of the equivalent coast arc
    const Vec3 rc1 = r - 0.1 * rthr - (tgo / 30.0) * vthr;
    const Vec3 vc1 = v + (1.2 / tgo) * rthr - 0.1 * vthr;
    Vec3 rc2, vc2;
    if (!gravity_arc(rc1, vc1, tgo, &rc2, &vc2)) kepler_failed = true;
    const Vec3 vgrav = vc2 - vc1;
    rgrav_ = rc2 - rc1 - vc1 * tgo;
    // step 8: predicted cutoff, desired state
    rp_ = r + v * tgo + rgrav_ + rthr;
    const Vec3 rpl = in_plane(rp_, iy);
    rd_ = tg.form == PegForm::Standard ? tg.r_d * normalized(rpl) : rpl;
    const Vec3 vd = desired_velocity(rd_, norm(rp_));
    // step 9: corrector
    const Vec3 vgo_new = vd - v - vgrav + vbias;
    const Vec3 dv = vgo_new - vgo_;
    vgo_ = vgo_ + s_.alpha_c * dv;
    out.rho = norm(dv);
    out.iterations = it + 1;
    lambda_ = lam;
    lambda_dot_ = ldot;
    t_lambda_ = t + I.J / I.L;
    tgo_prev_ = tgo;
    tgo_ = tgo;
    out.tgo = tgo;
    out.vgo = norm(vgo_);
    out.lambda_dot = nld;
    out.converged = out.rho <= std::max(s_.tol_abs, s_.tol_rel * out.vgo) && std::fabs(out.dtgo) <= s_.tol_tgo;
    if (!finite(vgo_) || !std::isfinite(tgo)) break;
    if (out.converged) break;
  }
  out.failed = kepler_failed || !finite(vgo_) || !std::isfinite(out.tgo) || !(out.rho <= std::max(s_.fail_abs, s_.fail_rel * out.vgo));
  return out;
}

}  // namespace fts::d4
