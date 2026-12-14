// Verification tests of SPEC 11 that do not need the 6DOF flight: V1, V2, V3, V4, V5 (planner
// part), V7, V8 (planner part and the mass sum). Each prints its numbers and returns the verdict.
#include <cmath>
#include <algorithm>
#include <functional>
#include <numbers>
#include <vector>

#include "azimuth.hpp"
#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "decided_config.hpp"
#include "mass_model.hpp"
#include "missions.hpp"
#include "planner.hpp"
#include "report.hpp"
#include "tests_d4.hpp"

namespace fts::d4 {

using fts::d3::max_keep_nan;
using fts::d3::say;
using fts::d3::verdict;

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kG0 = 9.80665;

// Gauss-Legendre nodes/weights on [-1, 1] (Newton on P_n).
struct GL {
  std::vector<double> x, w;
  explicit GL(int n) {
    x.resize(n);
    w.resize(n);
    for (int i = 0; i < n; ++i) {
      double z = std::cos(std::numbers::pi * (i + 0.75) / (n + 0.5)), pp = 0;
      for (int it = 0; it < 100; ++it) {
        double p1 = 1, p2 = 0;
        for (int j = 0; j < n; ++j) {
          const double p3 = p2;
          p2 = p1;
          p1 = ((2.0 * j + 1.0) * z * p2 - j * p3) / (j + 1.0);
        }
        pp = n * (z * p1 - p2) / (z * z - 1.0);
        const double dz = p1 / pp;
        z -= dz;
        if (std::fabs(dz) < 1e-16) break;
      }
      x[i] = z;
      w[i] = 2.0 / ((1.0 - z * z) * pp * pp);
    }
  }
};

// Composite Gauss-Legendre over [a, b] with breakpoints.
double quad(const std::function<double(double)>& f, double a, double b, const std::vector<double>& brk, int sub = 8) {
  static const GL g(20);
  std::vector<double> pts{a};
  for (double p : brk)
    if (p > a && p < b) pts.push_back(p);
  pts.push_back(b);
  double s = 0;
  for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
    const double h = (pts[k + 1] - pts[k]) / sub;
    for (int j = 0; j < sub; ++j) {
      const double c = pts[k] + (j + 0.5) * h, r = 0.5 * h;
      for (std::size_t i = 0; i < g.x.size(); ++i) s += r * g.w[i] * f(c + r * g.x[i]);
    }
  }
  return s;
}

double rel(double a, double b) { return std::fabs(a - b) / std::max(std::fabs(b), 1e-300); }
}  // namespace

bool test_v1() {
  say("== V1: thrust integrals (closed form R§1.1 (d)) vs numerical quadrature ==");
  // lists: B stage 2 remainder + coast + stage 3; a list starting with a coast; A stage 2 alone
  std::vector<std::vector<Phase>> lists = {
      {{true, 480e3, 480e3 / (345 * kG0), 30000.0, 120.0, 1},
       {false, 0, 0, 0, 2.0, -1},
       {true, 80e3, 80e3 / (345 * kG0), 12700.0, 230.0, 2}},
      {{false, 0, 0, 0, 2.0, -1},
       {true, 480e3, 480e3 / (345 * kG0), 45000.0, 200.0, 1},
       {false, 0, 0, 0, 3.5, -1},
       {true, 80e3, 80e3 / (345 * kG0), 12700.0, 150.0, 2}},
      {{true, 32e3, 32e3 / (345 * kG0), 3160.0, 260.0, 1}},
      {{true, 32e3, 32e3 / (345 * kG0), 3160.0, 0.7, 1}},
      {{true, 32e3, 32e3 / (345 * kG0), 3160.0, 30.0, 1}},   // t_b/tau 0.090 (series form)
      {{true, 32e3, 32e3 / (345 * kG0), 3160.0, 37.0, 1}},   // t_b/tau 0.111 (closed form)
      {{false, 0, 0, 0, 2.0, -1}, {true, 80e3, 80e3 / (345 * kG0), 7000.0, 5.1, 2}}};
  double worst = 0;
  for (std::size_t li = 0; li < lists.size(); ++li) {
    const auto& ph = lists[li];
    const ThrustIntegrals I = thrust_integrals(ph);
    std::vector<double> brk;
    double T = 0;
    for (const Phase& p : ph) brk.push_back(T += p.length);
    auto acc = [&](double t) {
      double s = 0;
      for (const Phase& p : ph) {
        if (t >= s && t < s + p.length) return p.burn ? p.thrust / (p.m0 - p.mdot * (t - s)) : 0.0;
        s += p.length;
      }
      return 0.0;
    };
    const double tg = I.tgo;
    const double L = quad(acc, 0, tg, brk);
    const double J = quad([&](double t) { return acc(t) * t; }, 0, tg, brk);
    const double H = quad([&](double t) { return acc(t) * t * t; }, 0, tg, brk);
    // double integrals evaluated as nested quadratures (independent of Fubini)
    auto inner = [&](int k) {
      return [&, k](double t) {
        std::vector<double> b2;
        for (double b : brk)
          if (b < t) b2.push_back(b);
        return quad([&](double s) { return acc(s) * std::pow(s, k); }, 0, t, b2, 2);
      };
    };
    const double S = quad(inner(0), 0, tg, brk, 4);
    const double Q = quad(inner(1), 0, tg, brk, 4);
    const double P = quad(inner(2), 0, tg, brk, 4);
    const double d[6] = {rel(I.L, L), rel(I.J, J), rel(I.H, H), rel(I.S, S), rel(I.Q, Q), rel(I.P, P)};
    double mx = 0;
    for (double x : d) mx = max_keep_nan(mx, x);
    worst = max_keep_nan(worst, mx);
    say("  list %zu (%zu phases, t_go %.3f s): rel. diff L %.1e J %.1e H %.1e S %.1e Q %.1e P %.1e", li, ph.size(),
        tg, d[0], d[1], d[2], d[3], d[4], d[5]);
  }
  const bool ok = worst <= 1e-9;
  say("  largest relative difference %.2e (criterion 1e-9): %s", worst, verdict(ok));
  say("");
  return ok;
}

bool test_v2() {
  say("== V2: elements <-> state round trips, apoapsis radius, inclination ==");
  struct C {
    Classical el;
  };
  const std::vector<Classical> cases = {
      {6878137.0, 0.0, 51.6 * kDeg, 0.3, 0.0, 1.0},
      {6878137.0, 1e-4, 97.6 * kDeg, 2.0, 1.0, 4.0},
      {24400e3, 0.7306, 6.0 * kDeg, 5.0, 3.0, 0.2},
      {7000e3, 0.05, 35.0 * kDeg, 1.0, 2.0, 3.1},
      {7578137.0, 0.002, 170.0 * kDeg, 4.0, 5.0, 6.0}};
  double worst = 0;
  for (const Classical& el : cases) {
    Vec3 r, v;
    elements_to_state(el, kMu, &r, &v);
    const TwoBody tb = two_body(r, v);
    // SPEC 11 revision 1: a, r_apo, i relative; e absolute
    const double da = rel(tb.a, el.a), de = std::fabs(tb.e - el.e), di = rel(tb.i, el.i);
    const double dra = rel(tb.r_apo, el.a * (1 + el.e));
    // independent conversion: plan-1 elements (true anomaly -> mean anomaly)
    const double E = 2 * std::atan(std::sqrt((1 - el.e) / (1 + el.e)) * std::tan(el.nu / 2));
    double M = E - el.e * std::sin(E);
    M = std::fmod(M + 2 * std::numbers::pi, 2 * std::numbers::pi);
    const fts::State6 s6 = fts::elements_to_rv({el.a, el.e, el.i, el.raan, el.argp, M}, kMu);
    const double dpos = norm(s6.r - r) / norm(r), dvel = norm(s6.v - v) / norm(v);
    const double mx = max_keep_nan({da, de, di, dra, dpos, dvel});
    worst = max_keep_nan(worst, mx);
    say("  a %.0f e %.4f i %.1f: rel. diff a %.1e, e absolute %.1e (relative %.1e), i %.1e, r_apo %.1e; vs plan-1 r "
        "%.1e v %.1e",
        el.a, el.e, el.i / kDeg, da, de, el.e > 0 ? de / el.e : 0.0, di, dra, dpos, dvel);
  }
  const bool ok = worst <= 1e-12;
  say("  largest difference (a, r_apo, i relative; e absolute) %.2e (criterion 1e-12): %s", worst, verdict(ok));
  // added check: Kepler propagation (universal variables) vs the element propagation
  double wk = 0;
  for (const Classical& el : cases) {
    Vec3 r0, v0, r1, v1, r2, v2;
    elements_to_state(el, kMu, &r0, &v0);
    const double n = std::sqrt(kMu / (el.a * el.a * el.a));
    for (double dt : {1.0, 400.0, 3000.0}) {
      kepler_propagate(r0, v0, dt, kMu, &r1, &v1);
      const double E0 = 2 * std::atan(std::sqrt((1 - el.e) / (1 + el.e)) * std::tan(el.nu / 2));
      double M = E0 - el.e * std::sin(E0) + n * dt, E = M;
      for (int it = 0; it < 50; ++it) E -= (E - el.e * std::sin(E) - M) / (1 - el.e * std::cos(E));
      Classical e2 = el;
      e2.nu = 2 * std::atan2(std::sqrt(1 + el.e) * std::sin(E / 2), std::sqrt(1 - el.e) * std::cos(E / 2));
      elements_to_state(e2, kMu, &r2, &v2);
      wk = max_keep_nan(wk, max_keep_nan(norm(r1 - r2) / norm(r2), norm(v1 - v2) / norm(v2)));
    }
  }
  say("  (added) Kepler propagation vs elements, largest relative difference %.2e (reported)", wk);
  say("");
  return ok;
}

namespace {
// Ideal single-stage / multi-stage PEG flight (V3, V4): planner in vacuum with inverse-square
// gravity, instant steering, PEG from the first step.
struct IdealCase {
  const char* name;
  double alt, speed, gamma_deg, lat_deg, heading_deg;
};

PlanFlight ideal_flight(const fts::d3::VehicleSpec& v, int stage, const PropArray& prop, const IdealCase& ic,
                        double h_target, const Environment& env, PlanConfig* used) {
  PlanConfig c;
  c.vehicle = v;
  c.instant_steering = true;
  c.h_plan = 0.1;
  c.record_table = false;
  c.continue_after_depletion = true;
  c.guidance.target.h_c = h_target;
  c.guidance.target.inc = 51.6 * kDeg;
  c.guidance.h_dir = 1e9;  // one burn
  c.guidance.peg_start_stage = stage;
  c.psi = 0;
  PlanStart s;
  const double lat = ic.lat_deg * kDeg, R = kRref + ic.alt;
  s.r = {R * std::cos(lat), 0, R * std::sin(lat)};
  const Vec3 up = normalized(s.r), east{0, 1, 0}, north = cross(up, east);
  const double hd = ic.heading_deg * kDeg, g = ic.gamma_deg * kDeg;
  s.v = ic.speed * (std::sin(g) * up + std::cos(g) * (std::cos(hd) * north + std::sin(hd) * east));
  s.prop = prop;
  s.stage = stage;
  s.fairing = false;
  *used = c;
  return fly_plan(c, env, &s);
}
}  // namespace

bool test_v3(std::vector<double>* resid, std::vector<double>* mass_checks) {
  say("== V3: ideal single-stage PEG (point mass, inverse square, vacuum, instant steering) ==");
  AnalyticConfig ac;
  ac.rotating = false;
  const AnalyticEnvironment env(ac);
  fts::d3::VehicleSpec v = fts::d3::rocket_a();
  v.fairing_length = 0;
  v.fairing_mass = 0;
  const std::vector<IdealCase> cases = {{"c1", 90e3, 3200, 30, 30, 40},
                                        {"c2", 80e3, 3300, 18, 30, 45},
                                        {"c3", 100e3, 3600, 8, 30, 50},
                                        {"c6", 90e3, 3400, 20, 30, 37}};
  bool ok = true;
  for (const IdealCase& ic : cases) {
    PlanConfig c;
    const PlanFlight f = ideal_flight(v, 1, {0, 2600, 0}, ic, 200e3, env, &c);
    const double rd = kRref + 200e3, vd = std::sqrt(kMu / rd);
    const Vec3 h = cross(f.r_end, f.v_end);
    const double dr = norm(f.r_end) - rd, dv = norm(f.v_end) - vd;
    const double dg = std::asin(dot(f.r_end, f.v_end) / (norm(f.r_end) * norm(f.v_end))) / kDeg;
    const double di = (std::acos(h.z / norm(h)) - 51.6 * kDeg) / kDeg;
    const bool pass = f.ok && std::fabs(dr) <= 10 && std::fabs(dv) <= 0.01 && std::fabs(dg) <= 0.001 &&
                      std::fabs(di) <= 0.001;
    ok = ok && pass;
    resid->push_back(std::fabs(fts::rv_to_elements({f.r_end, f.v_end}, kMu).a - (kRref + 200e3)));
    mass_checks->push_back(f.mass_check / f.mass_end);
    say("  %s: %s dr %+.4f m, dv %+.6f m/s, gamma %+.7f deg, di %+.7f deg; pre-iteration %d passes (%s), calls %d, "
        "flags %d, max rho %.3g m/s, remaining %.2f kg: %s",
        ic.name, f.ok ? "ok" : f.fail.c_str(), dr, dv, dg, di, f.gs.pre_iterations,
        f.gs.pre_converged ? "converged" : "NOT converged", f.gs.calls, f.gs.flags, f.gs.max_rho, f.remaining,
        verdict(pass));
  }
  say("  criteria: radius 10 m, speed 0.01 m/s, flight-path angle and plane 0.001 deg: %s", verdict(ok));
  say("");
  return ok;
}

bool test_v4(std::vector<double>* resid, std::vector<double>* mass_checks) {
  say("== V4: multi-stage PEG with a coast (B stage 2 remainder + 2 s + stage 3), ideal conditions ==");
  say("  (a) first converged prediction vs actual cutoff <= 1 %% of the first t_go; (b) predicted cutoff of the last "
      "call before stage-2 burnout vs the first call after stage-3 ignition <= 0.1 s");
  AnalyticConfig ac;
  ac.rotating = false;
  const AnalyticEnvironment env(ac);
  fts::d3::VehicleSpec v = fts::d3::rocket_b();
  v.fairing_length = 0;
  v.fairing_mass = 0;
  const std::vector<IdealCase> cases = {{"b1", 100e3, 3000, 15, 30, 40}, {"b2", 80e3, 2800, 20, 30, 45},
                                        {"b3", 120e3, 3200, 10, 30, 42}, {"b4", 90e3, 2600, 25, 30, 44},
                                        {"b5", 110e3, 3400, 12, 30, 41}, {"b6", 70e3, 2500, 22, 30, 46},
                                        {"b7", 130e3, 3000, 8, 30, 43},  {"b8", 95e3, 3100, 18, 30, 40}};
  bool ok_a = true, ok_b = true, ok_f = true;
  for (const IdealCase& ic : cases) {
    PlanConfig c;
    const PlanFlight f = ideal_flight(v, 1, {0, 20000, 6000}, ic, 250e3, env, &c);
    const double diff = f.t_cut1 - f.gs.t_cut_pred_first;
    // first converged call: its t_go
    double tgo_first = std::nan("");
    for (const PegCall& pc : f.gs.log)
      if (pc.converged) {
        tgo_first = pc.tgo;
        break;
      }
    // (b) last call with stage 2 burning, first call with stage 3 burning
    double pb = std::nan(""), pa = std::nan("");
    for (const PegCall& pc : f.gs.log) {
      if (pc.stage == 1 && pc.burning) pb = pc.t + pc.tgo;
      if (pc.stage == 2 && pc.burning && std::isnan(pa)) pa = pc.t + pc.tgo;
    }
    const double lim_a = 0.01 * tgo_first;  // coordinator 1b: 1 % of the first t_go [가정]
    const bool pass_a = f.ok && std::fabs(diff) <= lim_a;
    const bool pass_b = std::fabs(pa - pb) <= 0.1;
    ok_a = ok_a && pass_a;
    ok_b = ok_b && pass_b;
    ok_f = ok_f && f.ok;
    resid->push_back(std::fabs(fts::rv_to_elements({f.r_end, f.v_end}, kMu).a - (kRref + 250e3)));
    mass_checks->push_back(f.mass_check / f.mass_end);
    say("  %s (%.0f km, %.0f m/s, %.0f deg): %s first converged prediction %.3f s (t_go %.1f s), actual %.3f s, "
        "difference %+.4f s (limit %.3f): %s; across the staging %.3f -> %.3f s, step %+.4f s: %s",
        ic.name, ic.alt / 1e3, ic.speed, ic.gamma_deg, f.ok ? "ok" : f.fail.c_str(), f.gs.t_cut_pred_first,
        tgo_first, f.t_cut1, diff, lim_a, verdict(pass_a), pb, pa, pa - pb, verdict(pass_b));
  }
  const bool ok = ok_a && ok_b && ok_f;
  say("  (a) %s, (b) %s: %s", verdict(ok_a), verdict(ok_b), verdict(ok));
  say("");
  return ok;
}

bool test_v5(const std::vector<double>& resid) {
  say("== V5: engine cutoff, |f - target| at the cutoff state from the plan-1 elements (planner flights of V3, V4) ==");
  double worst = 0;
  for (double r : resid) worst = max_keep_nan(worst, r);
  const bool ok = !resid.empty() && worst <= 0.1;
  say("  %zu cutoffs, largest |f - target| %.3e m (criterion 0.1 m): %s (the 6DOF cutoffs are in REF)", resid.size(),
      worst, verdict(ok));
  say("");
  return ok;
}

bool test_v7() {
  say("== V7: launch direction ==");
  const double vt = 7800, rs = 6371e3;
  bool ok = true;
  double worst = 0;
  // due east: i = phi_c
  for (double lat : {5.0, 34.819, -35.0}) {
    const LaunchDirection d = launch_direction(lat * kDeg, std::fabs(lat) * kDeg, vt, rs, lat < 0);
    const double e = max_keep_nan(std::fabs(d.sigma_inertial - std::numbers::pi / 2),
                                  std::fabs(d.psi - std::numbers::pi / 2));
    worst = max_keep_nan(worst, e);
    say("  due east, phi_c %.3f: Sigma_I %.15f deg, psi %.15f deg", lat, d.sigma_inertial / kDeg, d.psi / kDeg);
  }
  // two solutions symmetric, and the component form of R§5.1 (4.90)-(4.92)
  for (double inc : {51.6, 97.6, 35.0, 6.0}) {
    const double lat = inc == 6.0 ? 4.96 : 34.819;
    const LaunchDirection n = launch_direction(lat * kDeg, inc * kDeg, vt, rs, false);
    const LaunchDirection s = launch_direction(lat * kDeg, inc * kDeg, vt, rs, true);
    const double sym = std::fabs(std::remainder(s.psi - (std::numbers::pi - n.psi), 2 * std::numbers::pi));
    const double ve = c::OMEGA_EARTH * rs * std::cos(lat * kDeg);
    const double vr = std::sqrt(ve * ve + vt * vt - 2 * ve * vt * std::sin(n.sigma_inertial));
    const double so = n.sigma_inertial - std::asin(ve / vr * std::cos(n.sigma_inertial));
    const double comp = std::fabs(std::remainder(so - n.psi, 2 * std::numbers::pi));
    const double inc_back = std::acos(std::cos(lat * kDeg) * std::sin(n.sigma_inertial));
    const double dinc = std::fabs(inc_back - inc * kDeg);
    worst = max_keep_nan(worst, max_keep_nan({sym, comp, dinc}));
    say("  i %.1f, phi_c %.3f: north psi %.6f, south psi %.6f deg; symmetry %.1e, component form %.1e, i back %.1e rad",
        inc, lat, n.psi / kDeg, s.psi / kDeg, sym, comp, dinc);
  }
  bool threw = false;
  try {
    launch_direction(34.819 * kDeg, 30.0 * kDeg, vt, rs, false);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  say("  i 30 deg < phi_c: input error raised: %s", threw ? "yes" : "NO");
  ok = ok && threw;
  // plane normal through a position
  {
    const Vec3 r{4e6, 3e6, 3.5e6}, h{0.1, -0.7, 0.6};
    bool good = false;
    const Vec3 nn = plane_normal(r, 51.6 * kDeg, h, &good);
    const double e = max_keep_nan(std::fabs(nn.z - std::cos(51.6 * kDeg)), std::fabs(dot(nn, normalized(r))));
    worst = max_keep_nan(worst, e);
    say("  plane normal: n_z - cos i %.1e, n . r %.1e (%s)", nn.z - std::cos(51.6 * kDeg), dot(nn, normalized(r)),
        good ? "found" : "NOT found");
    ok = ok && good;
  }
  const bool formula_ok = worst <= 1e-12;
  say("  formula values: largest difference %.2e (criterion 1e-12): %s", worst, verdict(formula_ok));
  // mirror flight in a symmetric environment (J2, exponential atmosphere): 35 N north solution
  // vs 35 S south solution, fixed theta_k, planner
  double wm = 0;
  {
    AnalyticConfig n_cfg;
    n_cfg.j2 = 1.0826267e-3;
    n_cfg.atmosphere = true;
    n_cfg.site_lat = 35.0 * kDeg;
    AnalyticConfig s_cfg = n_cfg;
    s_cfg.site_lat = -35.0 * kDeg;
    const AnalyticEnvironment en(n_cfg), es(s_cfg);
    const Mission m = mission_by_name("A500");
    RunSettings rs0;
    PlanConfig c = plan_config(m, rs0);
    c.theta_k = 2.0 * kDeg;
    c.h_plan = 0.05;
    c.record_table = false;
    const PlanFlight fn = fly_plan(c, en);
    c.south = true;
    const PlanFlight fs = fly_plan(c, es);
    const TwoBody a = two_body(fn.r_end, fn.v_end), b = two_body(fs.r_end, fs.v_end);
    wm = max_keep_nan({rel(b.a, a.a), std::fabs(b.e - a.e) / std::max(a.e, 1e-300), rel(b.i, a.i),
                       std::fabs(fs.remaining - fn.remaining) / std::fabs(fn.remaining)});
    const Vec3 mr{fs.r_end.x, fs.r_end.y, -fs.r_end.z};
    say("  mirror (A500, theta 2 deg, symmetric J2 world): %s / %s; a %.6f / %.6f km, e %.3e / %.3e, i %.6f / %.6f deg,"
        " remaining %.4f / %.4f kg, end position mirror difference %.3e m",
        fn.ok ? "ok" : fn.fail.c_str(), fs.ok ? "ok" : fs.fail.c_str(), a.a / 1e3, b.a / 1e3, a.e, b.e, a.i / kDeg,
        b.i / kDeg, fn.remaining, fs.remaining, norm(mr - fn.r_end));
    ok = ok && fn.ok && fs.ok;
  }
  const bool mirror_ok = wm <= 1e-6;
  say("  mirror: largest relative element difference %.2e (criterion 1e-6): %s", wm, verdict(mirror_ok));
  ok = ok && formula_ok && mirror_ok;
  say("  V7: %s", verdict(ok));
  say("");
  return ok;
}

bool test_v8(const std::vector<double>& mass_checks) {
  say("== V8: mass bookkeeping ==");
  double worst = 0;
  for (double x : mass_checks) worst = max_keep_nan(worst, std::fabs(x));
  // the planner's mass sum vs the D3 mass model, every configuration
  double wm = 0;
  for (const char* rk : {"A", "B"}) {
    const fts::d3::VehicleSpec v = fts::d3::rocket_by_name(rk);
    const fts::d3::MassModel mm(v);
    for (int b = 0; b < v.n_stages(); ++b)
      for (bool fair : {true, false}) {
        fts::d3::PropArray p{};
        for (int k = 0; k < v.n_stages(); ++k) p[k] = 0.37 * v.stages[k].prop_mass;
        double m = v.payload_mass + (fair ? v.fairing_mass : 0);
        for (int k = b; k < v.n_stages(); ++k) m += v.stages[k].dry_mass + p[k];
        const double mmass = mm.properties({b, fair}, p).mass;
        wm = max_keep_nan(wm, std::fabs(m - mmass) / mmass);
      }
  }
  const bool ok = !mass_checks.empty() && worst <= 1e-9 && wm <= 1e-9;
  say("  planner flights (V3, V4): largest |m_f - (m_0 - burned - dropped)| / m_f %.2e; mass sum vs D3 mass model %.2e "
      "(criterion 1e-9, revision 1): %s (the REF flights are in REF)",
      worst, wm, verdict(ok));
  say("");
  return ok;
}

}  // namespace fts::d4

namespace fts::d4 {

namespace {
// Ideal flight (vacuum, inverse square, instant steering) with a free guidance setup.
PlanFlight ideal_run(const fts::d3::VehicleSpec& v, int stage, const PropArray& prop, const IdealCase& ic,
                     const std::function<void(GuidanceConfig&)>& setup) {
  AnalyticConfig ac;
  ac.rotating = false;
  const AnalyticEnvironment env(ac);
  PlanConfig c;
  c.vehicle = v;
  c.vehicle.fairing_length = 0;
  c.vehicle.fairing_mass = 0;
  c.instant_steering = true;
  c.h_plan = 0.1;
  c.record_table = false;
  c.guidance.peg_start_stage = stage;
  c.psi = 0;
  setup(c.guidance);
  PlanStart s;
  const double lat = ic.lat_deg * kDeg, R = kRref + ic.alt;
  s.r = {R * std::cos(lat), 0, R * std::sin(lat)};
  const Vec3 up = normalized(s.r), east{0, 1, 0}, north = cross(up, east);
  const double hd = ic.heading_deg * kDeg, g = ic.gamma_deg * kDeg;
  s.v = ic.speed * (std::sin(g) * up + std::cos(g) * (std::cos(hd) * north + std::sin(hd) * east));
  s.prop = prop;
  s.stage = stage;
  s.fairing = false;
  return fly_plan(c, env, &s);
}
double elem_err_a(const PlanFlight& f, double a_star) {
  return fts::rv_to_elements({f.r_end, f.v_end}, kMu).a - a_star;
}
}  // namespace

// R1 (review finding 1): two-burn mission with a stage reduction; the second burn is the first
// ignition of the next stage and must be cut by the condition (SPEC 5.2 revision 1).
bool test_r1() {
  say("== R1: stage reduction, second burn on the next stage (test rocket, ideal conditions) ==");
  const fts::d3::VehicleSpec v = test_rocket(500);
  bool ok = true;
  {
    const IdealCase ic{"circ400", 100e3, 3000, 15, 30, 40};
    const PlanFlight f = ideal_run(v, 1, {0, 30000, 500}, ic, [](GuidanceConfig& g) {
      g.target.h_c = 400e3;
      g.target.inc = 51.6 * kDeg;
    });
    const double da = elem_err_a(f, kRref + 400e3);
    const bool pass = f.ok && f.t_cut2 > 0 && f.t_sep2 < 0 && std::fabs(da) <= 1000 && f.gs.cut_stage1 == 1;
    ok = ok && pass;
    say("  400 km two burns: %s; cut 1 %.2f s (stage %d), re-ignition %.2f s, cut 2 %.2f s, da %+.3f m, remaining "
        "(stage 3) %.2f kg: %s",
        f.ok ? "ok" : f.fail.c_str(), f.t_cut1, f.gs.cut_stage1 + 1, f.t_ig, f.t_cut2, da, f.remaining, verdict(pass));
  }
  {
    const IdealCase ic{"gto", 120e3, 4200, 8, 30, 81};
    const PlanFlight f = ideal_run(v, 1, {0, 30000, 500}, ic, [](GuidanceConfig& g) {
      g.target.elliptic = true;
      g.target.h_p = 250e3;
      g.target.h_a = 35786e3;
      g.target.inc = 31 * kDeg;
    });
    const double da = elem_err_a(f, 0.5 * (2 * kRref + 250e3 + 35786e3));
    const bool pass = f.ok && f.t_cut2 < 0 && std::fabs(da) <= 1000 && f.gs.cut_stage1 == 1;
    ok = ok && pass;
    say("  GTO one burn: %s; cut %.2f s (stage %d), da %+.3f m: %s", f.ok ? "ok" : f.fail.c_str(), f.t_cut1,
        f.gs.cut_stage1 + 1, da, verdict(pass));
  }
  say("  R1: %s", verdict(ok));
  say("");
  return ok;
}

constexpr double kR2BandLo = 3439, kR2BandHi = 3447;  // SPEC 5.2 revision 2 (117f9c2), known limitation [m/s]

// R2 (finding 2): a reduction is decided again in every pass; a transient reduction of the first
// passes (crude v_go) must not stay. Start speeds around the point where stage 2 just suffices.
bool test_r2() {
  say("== R2: stage reduction decided per pass (test rocket, one burn, start speed scan) ==");
  const fts::d3::VehicleSpec v = test_rocket(500);
  bool ok = true;
  int n_red = 0, n_full = 0, n_trans = 0, n_known = 0;
  std::vector<double> speeds;
  for (double sp = 3000; sp <= 4600; sp += 100) speeds.push_back(sp);
  for (double sp = 3380; sp <= 3500 + 1e-9; sp += 2) speeds.push_back(sp);  // across the switch, 2 m/s
  std::sort(speeds.begin(), speeds.end());
  speeds.erase(std::unique(speeds.begin(), speeds.end()), speeds.end());
  double prev_j = std::nan(""), prev_sp = 0, max_jump = 0, sp_jump = 0;
  for (double sp : speeds) {
    const IdealCase ic{"s", 120e3, sp, 8, 30, 81};
    const PlanFlight f = ideal_run(v, 1, {0, 30000, 500}, ic, [](GuidanceConfig& g) {
      g.target.elliptic = true;
      g.target.h_p = 250e3;
      g.target.h_a = 35786e3;
      g.target.inc = 31 * kDeg;
    });
    const double da = elem_err_a(f, 0.5 * (2 * kRref + 250e3 + 35786e3));
    int first_pass_stage = -1;
    if (!f.gs.log.empty()) first_pass_stage = f.gs.log.front().final_stage;
    const bool reached = f.ok && std::fabs(da) <= 1000;
    const bool pass_flight = f.ok && (reached || f.remaining < 0);  // a real shortage (stage 3 used up) is allowed
    // SPEC 5.2 revision 2: known limitation inside 3,440-3,446 m/s; there a flight may end as a PEG
    // convergence failure (reported, not hidden), anything else is a failure of the test
    const bool in_band = sp >= kR2BandLo - 1e-9 && sp <= kR2BandHi + 1e-9;
    const bool known = !pass_flight && in_band && f.fail == "PEG convergence failure";
    if (known) ++n_known;
    const bool pass = pass_flight || known;
    if (f.gs.cut_stage1 == 1) ++n_red;
    else ++n_full;
    int transient = 0;  // calls whose first pass dropped stage 3 but whose last pass did not
    for (const PegCall& pc : f.gs.log)
      if (pc.first_pass_final_stage >= 0 && pc.first_pass_final_stage < pc.final_stage) ++transient;
    if (transient > 0) ++n_trans;
    if (!f.ok)
      for (const PegCall& pc : f.gs.log)
        say("      call t %.2f: passes %d rho %.3g |v_go| %.1f t_go %.2f final stage %d (first pass %d)%s", pc.t,
            pc.iterations, pc.rho, pc.vgo, pc.tgo, pc.final_stage + 1, pc.first_pass_final_stage + 1,
            pc.failed ? " FAILED" : "");
    ok = ok && pass;
    say("  start %.0f m/s: %s cut stage %d, calls ending reduced %d / held %d of %d, transient reductions %d, flags %d, "
        "max rho %.3g, failures %d, da %+.3f m, J %.3f kg: %s",
        sp, f.ok ? "ok" : f.fail.c_str(), f.gs.cut_stage1 + 1, f.gs.calls_reduced, f.gs.calls_held, f.gs.calls,
        transient, f.gs.flags, f.gs.max_rho, f.gs.failures, da, f.remaining, verdict(pass));
    // continuity of J between neighbouring successful flights (a failed flight is skipped)
    if (f.ok) {
      if (sp - prev_sp <= 2.0 + 1e-9 && !std::isnan(prev_j) && std::fabs(f.remaining - prev_j) > max_jump)
        max_jump = std::fabs(f.remaining - prev_j), sp_jump = sp;
      prev_j = f.remaining;
      prev_sp = sp;
    } else {
      prev_j = std::nan("");
    }
    (void)first_pass_stage;
  }
  say("  cut on stage 2: %d, on stage 3: %d; flights with a transient reduction (first pass reduced, last pass not): %d",
      n_red, n_full, n_trans);
  say("  continuity: largest change of J between neighbouring successful 2 m/s starts %.3f kg (at %.0f m/s; J may "
      "jump at the reduction boundary, SPEC 3.5)",
      max_jump, sp_jump);
  say("  known limitation (SPEC 5.2 revision 2): %d flight(s) inside %.0f-%.0f m/s ended as PEG convergence failures; "
      "outside the band every flight must reach the target",
      n_known, kR2BandLo, kR2BandHi);
  say("  R2: %s%s", verdict(ok), n_known > 0 ? " (with the known limitation above)" : "");
  say("");
  return ok;
}

// R3 (finding 3a): freeze when "predicted cutoff of the last call - now" < T_freeze, every step.
bool test_r3() {
  say("== R3: freeze timing with T_g 2 s (ideal, V3 cases) ==");
  fts::d3::VehicleSpec v = fts::d3::rocket_a();
  bool ok = true;
  for (double tf : {2.0, 1.0}) {
    for (const IdealCase& ic : {IdealCase{"c1", 90e3, 3200, 30, 30, 40}, IdealCase{"c3", 100e3, 3600, 8, 30, 50},
                                IdealCase{"c6", 90e3, 3400, 20, 30, 37}}) {
      const PlanFlight f = ideal_run(v, 1, {0, 2600, 0}, ic, [tf](GuidanceConfig& g) {
        g.target.h_c = 200e3;
        g.target.inc = 51.6 * kDeg;
        g.h_dir = 1e9;
        g.t_g = 2.0;
        g.t_freeze = tf;
      });
      const double tg = f.gs.tgo_freeze1;
      const bool pass = f.ok && tg > tf - 0.1 && tg <= tf && !f.gs.cutoff_late;
      ok = ok && pass;
      say("  T_freeze %.0f s, %s: %s t_go at the freeze %.4f s, late %d, da %+.3f m: %s", tf, ic.name,
          f.ok ? "ok" : f.fail.c_str(), tg, f.gs.cutoff_late ? 1 : 0, elem_err_a(f, kRref + 200e3), verdict(pass));
    }
  }
  say("  R3: %s", verdict(ok));
  say("");
  return ok;
}

// R4 (finding 3b/c): the first-burn condition is armed only with a > |r|; f must not decrease
// while armed (planner verdict). A500 reference planner flight.
bool test_r4() {
  say("== R4: arming of the apoapsis condition and monotonic f (A500 planner, theta 2.7927 deg) ==");
  const Mission m = mission_by_name("A500");
  RunSettings rs;
  PlanConfig c = plan_config(m, rs);
  c.theta_k = 2.7927 * kDeg;
  c.guidance.apogee_bias = -3384.7;
  c.record_table = false;
  const WorldEnvironment env(world_for(m.site_lat_deg));
  const PlanFlight f = fly_plan(c, env);
  const bool pass = f.ok && f.gs.decreases == 0 && f.gs.monotonic && !f.gs.cutoff_late;
  say("  %s; f decreases while armed %d (last at %.3f s), late %d, armed at %.3f s, cut %.3f s: %s",
      f.ok ? "ok" : f.fail.c_str(), f.gs.decreases, f.gs.t_last_decrease, f.gs.cutoff_late ? 1 : 0, f.gs.t_armed1,
      f.t_cut1, verdict(pass));
  say("");
  return pass;
}

// R5 (finding 4): "the PEG does not know the fairing": the burning stage with the current mass,
// later stages with their ignition mass without the fairing.
bool test_r5() {
  say("== R5: phase masses with the fairing attached (B, stage 2 burning) ==");
  const fts::d3::VehicleSpec v = fts::d3::rocket_b();
  AnalyticConfig ac;
  const AnalyticEnvironment env(ac);
  GuidanceConfig gc;
  gc.target.h_c = 400e3;
  gc.target.inc = 51.6 * kDeg;
  Nav n;
  n.stage = 1;
  n.engine_on = true;
  n.fairing = true;
  n.prop = {0, 20000, 6000};
  n.mass = v.payload_mass + v.fairing_mass + v.stages[1].dry_mass + 20000 + v.stages[2].dry_mass + 6000;
  bool ok = true;
  for (bool known : {false, true}) {
    gc.fairing_known = known;
    gc.t_fairing_plan = known ? 30.0 : -1;
    const Guidance g(gc, v, env);
    const std::vector<Phase> ph = g.phase_list(n);
    const double m3 = ph.back().m0, want3 = v.payload_mass + v.stages[2].dry_mass + v.stages[2].prop_mass;
    const double m2 = ph.front().m0;
    bool pass = std::fabs(m3 - want3) < 1e-9 && std::fabs(m2 - n.mass) < 1e-9;
    if (known) {  // stage 2 split at 30 s, the second part without the fairing
      pass = pass && ph.size() == 4 && std::fabs(ph[0].length - 30.0) < 1e-12 &&
             std::fabs(ph[1].m0 - (n.mass - 30.0 * ph[0].mdot - v.fairing_mass)) < 1e-9;
    }
    ok = ok && pass;
    say("  fairing %s: %zu phases, stage-2 start mass %.1f kg (current %.1f), stage-3 start mass %.1f kg (want %.1f): %s",
        known ? "known (t 30 s)" : "unknown", ph.size(), m2, n.mass, m3, want3, verdict(pass));
  }
  say("  R5: %s", verdict(ok));
  say("");
  return ok;
}

}  // namespace fts::d4
