// Validation tests W0 (gust models), C2 (command smoothing), G1 (margin computation) of
// SPEC section 10.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <numbers>
#include <string>
#include <vector>

#include "command.hpp"
#include "experiment.hpp"
#include "gust.hpp"
#include "margins.hpp"
#include "report.hpp"
#include "tests.hpp"

namespace fts::d3 {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
std::string db(double x) {
  if (x >= 1e299) return "none";
  char b[32];
  std::snprintf(b, sizeof b, "%.4f", x);
  return b;
}
}  // namespace

// ------------------------------------------------------------------ W0
bool test_w0(const std::filesystem::path& dir) {
  say("== W0: gust models C and M (NASA/TM-2008-215633 eqs. 2.73, 2.74, 2.77, table 2-63) ==");
  bool ok = true;
  Csv csv(dir / "w0_gust.csv", "check,model,length_m,base_km,h_or_t,expected,computed,abs_error");
  auto check = [&](const char* what, const GustSpec& g, double h, double expected, double tol) {
    const double v = gust_value(g, h, h).w;
    const double e = std::fabs(v - expected);
    csv.row({static_cast<double>(g.model), g.length, g.base_alt / 1e3, h, expected, v, e}, what);
    if (!(e <= tol)) {
      say("  %s: model %d length %g H_b %g m at %g: expected %.6f, got %.6f", what, static_cast<int>(g.model), g.length,
          g.base_alt, h, expected, v);
      ok = false;
    }
  };
  using rules::GustModel;
  // 1. values against the equations (hand values)
  const GustSpec c300{GustModel::Classical, 300, 8000};
  check("C300 below", c300, 7999.0, 0.0, 1e-12);
  check("C300 base", c300, 8000.0, 0.0, 1e-12);
  check("C300 mid ramp", c300, 8015.0, 4.5, 1e-12);
  check("C300 ramp top", c300, 8030.0, 9.0, 1e-12);
  check("C300 plateau", c300, 8150.0, 9.0, 1e-12);
  check("C300 down ramp mid", c300, 8285.0, 4.5, 1e-12);
  check("C300 top", c300, 8300.0, 0.0, 1e-12);
  check("C300 above", c300, 8301.0, 0.0, 1e-12);
  const GustSpec c60{GustModel::Classical, 60, 2000};
  check("C60 peak", c60, 2030.0, 9.0, 1e-12);
  check("C60 quarter", c60, 2045.0, 4.5, 1e-12);
  struct AmpCase {
    double hb, a;
  };
  for (const AmpCase& ac : {AmpCase{200, 6.0}, AmpCase{300, 6.0}, AmpCase{650, 7.5}, AmpCase{1000, 9.0},
                            AmpCase{1000.001, 9.0}, AmpCase{14000, 9.0}}) {
    const double a = classical_amplitude(ac.hb);
    csv.row({1, 0, ac.hb / 1e3, ac.hb, ac.a, a, std::fabs(a - ac.a)}, "C amplitude");
    if (std::fabs(a - ac.a) > 1e-5) ok = false, say("  C amplitude at %g m: %.6f (expected %.6f)", ac.hb, a, ac.a);
  }
  const GustSpec m150{GustModel::Model1997, 150, 8000};
  check("M150 peak (table 8 km)", m150, 8150.0, 10.67, 1e-12);
  check("M150 half", m150, 8075.0, 10.67 / 2, 1e-12);
  check("M150 top", m150, 8300.0, 0.0, 1e-12);
  const GustSpec m300{GustModel::Model1997, 300, 6000};
  check("M300 peak (table 6 km)", m300, 6300.0, 13.24, 1e-12);
  // 2. table interpolation (linear in altitude between rows)
  struct Interp {
    double dm, hb, vm;
  };
  for (const Interp& c : {Interp{150, 5000, (8.77 + 10.06) / 2}, Interp{300, 5000, (11.53 + 13.24) / 2},
                          Interp{300, 13000, (11.80 + 8.48) / 2}, Interp{150, 3000, (8.67 + 8.77) / 2},
                          Interp{300, 2500, 11.23 + 0.25 * (11.53 - 11.23)}, Interp{150, 14000, 6.07},
                          Interp{300, 2000, 11.23}, Interp{150, 12000, 8.60}}) {
    const double v = model1997_vm(c.dm, c.hb);
    csv.row({2, c.dm, c.hb / 1e3, c.hb, c.vm, v, std::fabs(v - c.vm)}, "table 2-63 interpolation");
    if (std::fabs(v - c.vm) > 1e-12) ok = false, say("  V_m(%g m, %g m) = %.6f, expected %.6f", c.dm, c.hb, v, c.vm);
  }
  // 3. continuity at the ends and joins, value and slope, every shape and scan altitude
  double worst_jump = 0, worst_slope_jump = 0, worst_deriv = 0;
  for (const auto& sh : rules::kGustShapes)
    for (double km : rules::kGustBaseAltitudesKm) {
      GustSpec g{sh.model, sh.length_m, km * 1000.0};
      std::vector<double> joins = {g.base_alt, g.top_alt()};
      if (sh.model == GustModel::Classical) joins.push_back(g.base_alt + 30), joins.push_back(g.top_alt() - 30);
      else joins.push_back(g.base_alt + sh.length_m);
      for (double hj : joins) {
        const double eps = 1e-7;
        const GustValue a = gust_value(g, hj - eps, 0), b = gust_value(g, hj + eps, 0);
        worst_jump = max_keep_nan(worst_jump, std::fabs(a.w - b.w));
        worst_slope_jump = max_keep_nan(worst_slope_jump, std::fabs(a.dw_dh - b.dw_dh));
      }
      // 4. dW/dH against central differences inside the pieces
      double smax = 0;
      for (int i = 1; i < 400; ++i) smax = max_keep_nan(smax, std::fabs(gust_value(g, g.base_alt + (g.top_alt() - g.base_alt) * i / 400.0, 0).dw_dh));
      for (int i = 1; i < 400; ++i) {
        const double h = g.base_alt + (g.top_alt() - g.base_alt) * (i + 0.37) / 400.0;
        const double dh = 1e-3;
        const double num = (gust_value(g, h + dh, 0).w - gust_value(g, h - dh, 0).w) / (2 * dh);
        worst_deriv = max_keep_nan(worst_deriv, std::fabs(num - gust_value(g, h, 0).dw_dh) / smax);
      }
    }
  csv.row({0, 0, 0, 0, 0, worst_jump, worst_jump}, "largest value jump at a join (eps 1e-7 m)");
  csv.row({0, 0, 0, 0, 0, worst_slope_jump, worst_slope_jump}, "largest slope jump at a join");
  csv.row({0, 0, 0, 0, 0, worst_deriv, worst_deriv}, "dW/dH vs central difference (relative to max slope)");
  say("  continuity: largest value jump at the ends and joins %.2e m/s, slope jump %.2e 1/s; dW/dH vs central "
      "difference %.2e (relative to the largest slope)",
      worst_jump, worst_slope_jump, worst_deriv);
  ok = ok && worst_jump < 1e-6 && worst_slope_jump < 1e-4 && worst_deriv < 1e-6;
  // 5. time derivative in the flight: dW/dt = (dW/dH) Hdot, Hdot = up . (v - w_E x r)
  {
    const World& w = shared_world();
    const Vec3 r0 = w.site_position(30.0, 8100.0);
    const LocalFrame lf = w.local_frame(30.0, r0);
    const Vec3 v = 400.0 * lf.up + 900.0 * lf.east + cross(World::earth_rate(), r0);  // climbing, eastward
    auto r_at = [&](double t) { return r0 + (t - 30.0) * v; };
    double worst_hdot = 0, worst_w = 0;
    for (double t : {29.9, 30.0, 30.05, 30.2}) {
      const double hstep = 1e-4;
      const double num = (w.geodetic(t + hstep, r_at(t + hstep)).h - w.geodetic(t - hstep, r_at(t - hstep)).h) /
                         (2 * hstep);
      const LocalFrame f = w.local_frame(t, r_at(t));
      const double ana = dot(f.up, v - cross(World::earth_rate(), r_at(t)));
      worst_hdot = max_keep_nan(worst_hdot, std::fabs(num - ana) / std::fabs(ana));
      // scalar gust along this path: d/dt W(H(t)) vs (dW/dH) Hdot (model M300 at 8 km)
      const GustSpec g{GustModel::Model1997, 300, 8000};
      const double wn = (gust_value(g, w.geodetic(t + hstep, r_at(t + hstep)).h, 0).w -
                         gust_value(g, w.geodetic(t - hstep, r_at(t - hstep)).h, 0).w) /
                        (2 * hstep);
      const double wa = gust_value(g, w.geodetic(t, r_at(t)).h, 0).dw_dh * ana;
      worst_w = max_keep_nan(worst_w, std::fabs(wn - wa) / std::fabs(wa));
    }
    csv.row({0, 0, 0, 0, 0, worst_hdot, worst_hdot}, "Hdot = up.(v - wE x r) vs numerical (relative)");
    csv.row({0, 0, 0, 0, 0, worst_w, worst_w}, "dW/dt = (dW/dH) Hdot vs numerical along a path (relative)");
    say("  time derivative along a climbing path through M300 at 8 km: Hdot formula vs numerical %.2e, (dW/dH) Hdot "
        "vs numerical d/dt W(H(t)) %.2e (relative)",
        worst_hdot, worst_w);
    ok = ok && worst_hdot < 1e-6 && worst_w < 1e-6;
  }
  // 6. time gust (variant) at mid-duration = peak
  {
    GustSpec g;
    g.model = GustModel::TimeCosine;
    g.t0 = 60;
    g.duration = 3;
    g.peak = 20;
    check("time gust peak", g, 61.5, 20.0, 1e-12);
    check("time gust before", g, 59.9, 0.0, 1e-12);
  }
  say("W0 %s (values per the equations within 1e-12 m/s, table interpolation, continuity, derivatives within 1e-6)",
      verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ C2
bool test_c2(const std::filesystem::path& dir) {
  say("== C2: command smoothing (SPEC 6, 10): applied command rate <= %g deg/s, angular acceleration <= %g deg/s2 "
      "(relative 1e-6), steady lag of constant-rate targets <= 0.01 deg, step overshoot <= 0.02 deg ==",
      rules::kCmdRateLimitDps, rules::kCmdAccelLimitDps2);
  const FollowerParams p;
  const double dt = 1e-3;
  const double rlim = p.rate_limit * (1 + 1e-6), alim = p.accel_limit * (1 + 1e-6);
  Csv csv(dir / "c2_command.csv",
          "case,max_rate_dps,max_accel_dps2,steady_lag_deg,overshoot_deg,max_transient_lag_deg,settle_s");
  bool ok = true;
  const Quat q0 = from_axes({1, 0, 0}, {0, 1, 0}, {0, 0, 1});
  struct Case {
    std::string name;
    std::function<Quat(double)> target;  // raw target at time t
    double t_end;
    bool judge_lag, judge_overshoot;
    Vec3 axis;  // overshoot axis (steps)
    double step;
  };
  const Vec3 ey{0, 1, 0}, ez{0, 0, 1};
  auto rot = [&](const Vec3& ax, double a) { return from_axis_angle(ax, a) * q0; };
  std::vector<Case> cases;
  for (double r : {0.5, 1.0, 1.5})
    cases.push_back({"constant rate " + std::to_string(r).substr(0, 3) + " deg/s",
                     [=](double t) { return rot(ey, r * kDeg * t); }, 60, true, false, ey, 0});
  for (double s : {5.0, 0.5, 20.0, 90.0})
    cases.push_back({"step " + std::to_string(s).substr(0, 4) + " deg", [=](double) { return rot(ey, s * kDeg); },
                     s > 10 ? 120.0 : 40.0, false, s == 5.0, ey, s * kDeg});
  cases.push_back({"step 5 deg + rate 1 deg/s (same axis)", [=](double t) { return rot(ey, (5 + 1.0 * t) * kDeg); },
                   60, true, true, ey, 0});
  cases.push_back({"step -5 deg + rate 1 deg/s (against)", [=](double t) { return rot(ey, (-5 + 1.0 * t) * kDeg); },
                   60, true, true, ey, 0});
  cases.push_back({"step 5 deg about z + rate 1 deg/s about y",
                   [=](double t) { return from_axis_angle(ey, 1.0 * kDeg * t) * rot(ez, 5 * kDeg); }, 60, true, true,
                   ey, 0});
  cases.push_back({"rate 1 deg/s for 10 s then hold (pitch-over shape)",
                   [=](double t) { return rot(ey, std::min(t, 10.0) * kDeg); }, 40, false, false, ey, 0});
  cases.push_back({"rate 1 deg/s with a 3 deg jump at 20 s",
                   [=](double t) { return rot(ey, (t + (t >= 20 ? 3.0 : 0.0)) * kDeg); }, 60, true, true, ey, 0});
  for (const Case& c : cases) {
    AttitudeFollower f(p, q0);
    double max_r = 0, max_a = 0, lag_ss = 0, over = 0, max_lag = 0, settle = 0;
    Vec3 w_prev{0, 0, 0}, n0{0, 0, 0};
    const int n = static_cast<int>(std::lround(c.t_end / dt));
    for (int i = 0; i <= n; ++i) {
      const double t = i * dt;
      const Quat raw = c.target(t);
      f.update(raw, dt);
      // compare the applied attitude after the update with the target at the end of the frame
      const double t1 = t + dt;
      const Quat tgt = c.target(t1);
      const Vec3 phi = rotation_vector(tgt * conj(f.q()));  // from applied to target (ECI)
      const double lag = norm(phi);
      max_r = max_keep_nan(max_r, norm(f.w()));
      if (i > 0) max_a = max_keep_nan(max_a, norm(f.w() - w_prev) / dt);
      w_prev = f.w();
      max_lag = max_keep_nan(max_lag, lag);
      if (t1 >= c.t_end - 20) lag_ss = max_keep_nan(lag_ss, lag);
      if (lag > 0.01 * kDeg) settle = t1;
      // overshoot: how far the applied command passes the target along the initial error direction
      if (i == 0) n0 = norm(phi) > 0 ? phi / norm(phi) : Vec3{0, 0, 0};
      over = max_keep_nan(over, -dot(phi, n0));
    }
    bool pass = max_r <= rlim && max_a <= alim;
    if (c.judge_lag) pass = pass && lag_ss <= 0.01 * kDeg;
    if (c.judge_overshoot) pass = pass && over <= 0.02 * kDeg;
    ok = ok && pass;
    say("  %-50s rate max %.6f deg/s, accel max %.6f deg/s2, steady lag %.2e deg%s, overshoot %.4f deg%s, largest "
        "lag %.3f deg, within 0.01 deg after %.2f s -> %s",
        c.name.c_str(), max_r / kDeg, max_a / kDeg, lag_ss / kDeg, c.judge_lag ? "" : " (not judged)", over / kDeg,
        c.judge_overshoot ? "" : " (not judged)", max_lag / kDeg, settle, verdict(pass));
    csv.row({max_r / kDeg, max_a / kDeg, lag_ss / kDeg, over / kDeg, max_lag / kDeg, settle}, "\"" + c.name + "\"");
  }
  say("C2 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ G1
bool test_g1(const std::filesystem::path& dir) {
  say("== G1: margin computation against closed forms (SPEC 10) ==");
  Csv csv(dir / "g1_margins.csv", "case,quantity,expected,computed,abs_error,frequency_rad_s,expected_frequency");
  bool ok = true;
  // (1) L = w^2 / (s (s + 2 zeta w)), zeta 0.7: PM = atan(2 zeta / sqrt(sqrt(1 + 4 zeta^4) - 2 zeta^2))
  {
    const double z = 0.7, w = 1.0;
    const double pm_exact =
        std::atan(2 * z / std::sqrt(std::sqrt(1 + 4 * z * z * z * z) - 2 * z * z)) * 180 / std::numbers::pi;
    const double wc_exact = w * std::sqrt(std::sqrt(1 + 4 * z * z * z * z) - 2 * z * z);
    const LoopMargins m = loop_margins({w * w}, {0.0, 2 * z * w, 1.0}, 0.0);
    const bool pass = std::fabs(m.phase_deg - pm_exact) <= 0.1 && std::fabs(m.phase_deg - 65.2) <= 0.1 && m.stable &&
                      m.gain_increase_db >= 1e299 && m.gain_reduction_db >= 1e299;
    say("  (1) w^2/(s(s+2 zeta w)), zeta 0.7: phase margin %.4f deg at %.4f rad/s (closed form %.4f deg at %.4f; SPEC "
        "65.2); no phase crossover: gain margins %s / %s; closed loop %s -> %s",
        m.phase_deg, m.w_phase, pm_exact, wc_exact, db(m.gain_reduction_db).c_str(), db(m.gain_increase_db).c_str(),
        m.stable ? "stable" : "UNSTABLE", verdict(pass));
    csv.row({pm_exact, m.phase_deg, std::fabs(m.phase_deg - pm_exact), m.w_phase, wc_exact}, "1,phase_margin_deg");
    ok = ok && pass;
  }
  // (2) L = 1/(s(s+1)(s+2)): gain-increase margin 20 log10 6 = 15.563 dB at sqrt(2)
  {
    const double ge = 20 * std::log10(6.0);
    const LoopMargins m = loop_margins({1.0}, {0.0, 2.0, 3.0, 1.0}, 0.0);
    const bool pass = std::fabs(m.gain_increase_db - ge) <= 0.01 && std::fabs(m.w_gain_increase - std::sqrt(2.0)) < 1e-6 &&
                      m.stable && m.gain_reduction_db >= 1e299;
    say("  (2) 1/(s(s+1)(s+2)): gain-increase margin %.4f dB at %.6f rad/s (closed form %.4f dB at %.6f); phase margin "
        "%.2f deg; closed loop %s -> %s",
        m.gain_increase_db, m.w_gain_increase, ge, std::sqrt(2.0), m.phase_deg, m.stable ? "stable" : "UNSTABLE",
        verdict(pass));
    csv.row({ge, m.gain_increase_db, std::fabs(m.gain_increase_db - ge), m.w_gain_increase, std::sqrt(2.0)},
            "2,gain_increase_db");
    ok = ok && pass;
  }
  // (3) L = 2(s+1)/(s(s-1)): gain-reduction margin 20 log10 2 = 6.021 dB at 1 rad/s
  {
    const double gr = 20 * std::log10(2.0);
    const LoopMargins m = loop_margins({2.0, 2.0}, {0.0, -1.0, 1.0}, 0.0);
    const bool pass = std::fabs(m.gain_reduction_db - gr) <= 0.01 && std::fabs(m.w_gain_reduction - 1.0) < 1e-6 &&
                      m.stable && m.gain_increase_db >= 1e299;
    say("  (3) 2(s+1)/(s(s-1)): gain-reduction margin %.4f dB at %.6f rad/s (closed form %.4f dB at 1); phase margin "
        "%.2f deg at %.3f rad/s (closed form 36.87 deg at 2); closed loop %s -> %s",
        m.gain_reduction_db, m.w_gain_reduction, gr, m.phase_deg, m.w_phase, m.stable ? "stable" : "UNSTABLE",
        verdict(pass));
    csv.row({gr, m.gain_reduction_db, std::fabs(m.gain_reduction_db - gr), m.w_gain_reduction, 1.0},
            "3,gain_reduction_db");
    ok = ok && pass;
  }
  // (4) type-0 loop L = 2(s+1)/(s-1): L(0) = -2 lies on the negative real axis (a PD loop on an unstable
  // plant looks like this); gain-reduction margin 20 log10 2 = 6.021 dB at w -> 0, no other crossing.
  // Before the type-0 handling this case reported "none".
  {
    const double gr = 20 * std::log10(2.0);
    const LoopMargins m = loop_margins({2.0, 2.0}, {-1.0, 1.0}, 0.0);
    const bool pass = std::fabs(m.gain_reduction_db - gr) <= 0.01 && m.w_gain_reduction == 0.0 && m.stable &&
                      m.gain_increase_db >= 1e299;
    say("  (4) 2(s+1)/(s-1) (type 0): gain-reduction margin %s dB at w -> 0 (closed form %.4f dB); closed loop %s "
        "-> %s",
        db(m.gain_reduction_db).c_str(), gr, m.stable ? "stable" : "UNSTABLE", verdict(pass));
    csv.row({gr, m.gain_reduction_db, std::fabs(m.gain_reduction_db - gr), m.w_gain_reduction, 0.0},
            "4,gain_reduction_db_type0");
    ok = ok && pass;
  }
  // Routh-Hurwitz checks used for the closed-loop stability flag
  {
    const bool a = hurwitz_stable({6, 11, 6, 1});   // (s+1)(s+2)(s+3)
    const bool b = !hurwitz_stable({1, 1, 1, 1});   // s^3+s^2+s+1: roots on the imaginary axis
    const bool c = !hurwitz_stable({1, -1, 1});     // s^2 - s + 1
    const bool d = !hurwitz_stable({1, 3, 1, 0.5, 2});  // 2s^4+0.5s^3+s^2+3s+1: all coefficients > 0, unstable
    say("  Routh-Hurwitz: (s+1)(s+2)(s+3) stable %s, s^3+s^2+s+1 not stable %s, s^2-s+1 not stable %s, "
        "2s^4+0.5s^3+s^2+3s+1 not stable %s",
        a ? "yes" : "NO", b ? "yes" : "NO", c ? "yes" : "NO", d ? "yes" : "NO");
    ok = ok && a && b && c && d;
  }
  say("G1 %s (within 0.01 dB and 0.1 deg)", verdict(ok));
  say("");
  return ok;
}

}  // namespace fts::d3
