// M1 (mass model), J1 (angular-momentum conservation), J2 (jet damping of a burning
// cylinder). SPEC section 10.
#include <algorithm>
#include <cmath>
#include <numbers>

#include "aero_model.hpp"
#include "eom.hpp"
#include "mass_model.hpp"
#include "report.hpp"
#include "tests.hpp"

namespace fts::d3 {

namespace {
constexpr double kG0 = 9.80665;
constexpr double kPi = std::numbers::pi;

// ------------------------------------------------------------------ M1 hand calculation
// Independent of MassModel: midpoint rule for the ogive solid, explicit component sums.
struct Hand {
  double mass, s_cg, ix, it;
};

Hand hand_mass(const VehicleSpec& v, bool stage1_burnout) {
  const double R = v.radius(), S = kPi * R * R;
  struct Item {
    double m, s, ix, it_own;
  };
  std::vector<Item> items;
  {  // fairing + payload in the tangent-ogive volume (midpoint rule, 200000 slices)
    const double ln = v.fairing_length;
    const double rho_arc = (R * R + ln * ln) / (2 * R);
    const int n = 200000;
    double vol = 0, m1 = 0, r4 = 0, x2 = 0;
    for (int i = 0; i < n; ++i) {
      const double x = (i + 0.5) * ln / n, dx = ln / n;
      const double r = std::sqrt(rho_arc * rho_arc - (ln - x) * (ln - x)) - (rho_arc - R);
      const double a = kPi * r * r;
      vol += a * dx;
      m1 += a * x * dx;
      r4 += a * r * r * dx;  // pi r^4 dx
      x2 += a * x * x * dx;
    }
    const double m = v.fairing_mass + v.payload_mass, dens = m / vol, xc = m1 / vol;
    items.push_back({m, xc, dens * r4 / 2, dens * (r4 / 4 + x2) - m * xc * xc});
  }
  double top = v.fairing_length;
  for (int k = v.n_stages() - 1; k >= 0; --k) {
    const StageSpec& st = v.stages[k];
    const double L = st.length;
    items.push_back({st.dry_mass, top + L / 2, st.dry_mass * R * R, st.dry_mass * (R * R / 2 + L * L / 12)});
    const double mp = (stage1_burnout && k == 0) ? 0.0 : st.prop_mass;
    if (mp > 0) {
      const double h = mp / (v.prop_density * S);
      const double tank_bottom = top + L - st.engine_section;
      items.push_back({mp, tank_bottom - h / 2, mp * R * R / 2, mp * (R * R / 4 + h * h / 12)});
    }
    top += L;
  }
  Hand h{0, 0, 0, 0};
  for (const auto& it : items) {
    h.mass += it.m;
    h.s_cg += it.m * it.s;
  }
  h.s_cg /= h.mass;
  for (const auto& it : items) {
    h.ix += it.ix;
    h.it += it.it_own + it.m * (it.s - h.s_cg) * (it.s - h.s_cg);
  }
  return h;
}

fts::d2::AeroGeometry full_stack_geometry(const VehicleSpec& v) {
  fts::d2::AeroGeometry g;
  g.diameter = v.diameter;
  g.length = v.full_length();
  g.nose_length = v.fairing_length;
  g.nose_shape = fts::d2::NoseShape::TangentOgive;
  g.nozzle_exit_area = nozzle_exit_area(v, 0);
  return g;
}
}  // namespace

bool test_m1(const std::filesystem::path& dir) {
  say("== M1: mass model (SPEC 3) vs an independent hand calculation ==");
  bool ok = true;
  Csv csv(dir / "m1_mass.csv",
          "rocket,state,mass_kg,s_cg_m,ix_kgm2,it_kgm2,hand_mass,hand_s_cg,hand_ix,hand_it,"
          "max_rel_diff,x_pot_m,sm_alpha0_D,sm_d2_v7_D");
  const double d2_sm[2][2] = {{-6.64, -3.59}, {-7.19, -3.94}};  // decision 0005 3.2 table
  int ir = 0;
  for (const VehicleSpec& v : {rocket_a(), rocket_b()}) {
    const MassModel mm(v);
    const fts::d2::AeroModel aero(full_stack_geometry(v));
    const double xpot = aero.derived().x_potential;
    say("Rocket %s: D %.2f m, L %.2f m, fairing+payload %.0f kg in the ogive (V %.4f m3, centroid "
        "%.4f m = %.4f Ln)",
        v.name.c_str(), v.diameter, v.full_length(), v.fairing_mass + v.payload_mass,
        mm.fairing_volume(), mm.fairing_centroid(), mm.fairing_centroid() / v.fairing_length);
    for (int k = 0; k < v.n_stages(); ++k) {
      const double h0 = mm.fill_height(k, v.stages[k].prop_mass);
      const double tank = mm.tank_length(k);
      say("  %s: tank length %.3f m, h0 = %.4f m, tank/1.1 = %.4f m (h0 / (tank/1.1) = %.4f)",
          v.stages[k].name.c_str(), tank, h0, tank / 1.1, h0 / (tank / 1.1));
    }
    for (int st = 0; st < 2; ++st) {
      PropArray prop{};
      for (int k = 0; k < v.n_stages(); ++k) prop[k] = v.stages[k].prop_mass;
      if (st == 1) prop[0] = 0;
      const MassProperties p = mm.properties({0, true}, prop);
      const Hand h = hand_mass(v, st == 1);
      const double d = max_keep_nan({std::fabs(p.mass - h.mass) / h.mass, std::fabs(p.s_cg - h.s_cg) / h.s_cg,
                                 std::fabs(p.ix - h.ix) / h.ix, std::fabs(p.it - h.it) / h.it});
      const double sm = (xpot - p.s_cg) / v.diameter;
      ok = ok && d < 1e-6;
      say("  %-15s mass %.1f kg, s_cg %.4f m, Ix %.6g, It %.6g kg m2 | hand: %.1f, %.4f, %.6g, %.6g "
          "| max rel diff %.1e",
          st == 0 ? "lift-off" : "stage-1 burnout", p.mass, p.s_cg, p.ix, p.it, h.mass, h.s_cg, h.ix,
          h.it, d);
      say("    static margin (alpha -> 0, x_pot %.4f m): %.3f D (D2 V7 with stage mass at mid-length: "
          "%.2f D; change %+.3f D)",
          xpot, sm, d2_sm[ir][st], sm - d2_sm[ir][st]);
      csv.row({p.mass, p.s_cg, p.ix, p.it, h.mass, h.s_cg, h.ix, h.it, d, xpot, sm, d2_sm[ir][st]},
              v.name + (st == 0 ? ",liftoff" : ",stage1_burnout"));
    }
    ++ir;
  }
  say("M1 %s (criterion: hand calculation within 1e-6 relative)", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ J1
namespace {
struct J1Options {
  bool drop_idot = false;  // negative control: omit -Idot w
  bool drop_jet = false;   // negative control: omit -mdot r_e x (w x r_e)
  double exit_radius = 0;  // J1b: finite exit disc
  bool disc_ledger = true; // J1b: book the exhaust disc's own angular momentum
};

struct J1Result {
  double max_rel = 0, final_rel = 0, h0 = 0, t_end = 0;
};

J1Result run_j1(const VehicleSpec& v, const Vec3& w0, double t_end, double dt, const J1Options& o,
                Csv* csv) {
  const MassModel mm(v);
  const Configuration cfg{0, true};
  const StageSpec& s1 = v.stages[0];
  const double mdot = s1.thrust_vac / (s1.isp_vac * kG0);
  const double u_ex = s1.isp_vac * kG0;
  State y;
  y.q = Quat{};
  y.w = w0;
  for (int k = 0; k < v.n_stages(); ++k) y.prop[k] = v.stages[k].prop_mass;
  auto deriv = [&](const State& s) {
    StateDot d;
    const MassProperties p = mm.properties(cfg, s.prop);
    RotationTerms rt;
    rt.inertia = {p.ix, p.it, p.it};
    rt.inertia_dot = {-mdot * p.dix_dmp, -mdot * p.dit_dmp, -mdot * p.dit_dmp};
    if (o.drop_idot) rt.inertia_dot = {};
    rt.mdot = o.drop_jet ? 0.0 : mdot;
    rt.r_exit = {p.s_cg - mm.exit_station(cfg), 0, 0};
    rt.exit_radius = o.exit_radius;  // J1: point nozzle (R_e = 0); J1b: finite disc
    d.w = angular_acceleration(s.w, {0, 0, 0}, rt);
    d.q = quaternion_rate(s.q, s.w);
    d.prop[0] = -mdot;
    // Exhaust angular momentum about the fixed point O = the CG (translation removed: the
    // body slides so that its current CG stays at O; body point at C moves at
    // v_B = -(CG drift in the body), the gas leaves at v_B + w x r_e + u_rel).
    const Vec3 r_e{p.s_cg - mm.exit_station(cfg), 0, 0};
    const double xdot_cg = p.ds_cg_dmp * mdot;  // x_cg = -s_cg, s_cg' = ds/dm * (-mdot)
    const Vec3 v_b{-xdot_cg, 0, 0};
    const Vec3 v_ex = v_b + cross(s.w, r_e) + Vec3{-u_ex, 0, 0};
    Vec3 h_ex = mdot * cross(r_e, v_ex);
    if (o.disc_ledger && o.exit_radius > 0) {  // the exhaust disc's own angular momentum
      const double re2 = o.exit_radius * o.exit_radius;
      h_ex = h_ex + mdot * Vec3{re2 / 2.0 * s.w.x, re2 / 4.0 * s.w.y, re2 / 4.0 * s.w.z};
    }
    d.aux = rotate(s.q, h_ex);
    return d;
  };
  auto total_h = [&](const State& s) {
    const MassProperties p = mm.properties(cfg, s.prop);
    return rotate(s.q, Vec3{p.ix * s.w.x, p.it * s.w.y, p.it * s.w.z}) + s.aux;
  };
  const Vec3 h0 = total_h(y);
  J1Result r;
  r.h0 = norm(h0);
  const long n = std::lround(t_end / dt);
  for (long i = 1; i <= n; ++i) {
    const StateDot k1 = deriv(y);
    const StateDot k2 = deriv(advance(y, k1, dt / 2));
    const StateDot k3 = deriv(advance(y, k2, dt / 2));
    const StateDot k4 = deriv(advance(y, k3, dt));
    y = advance(y, combine4(k1, k2, k3, k4), dt);
    y.q = normalized(y.q);
    const double rel = norm(total_h(y) - h0) / r.h0;
    r.max_rel = max_keep_nan(r.max_rel, rel);
    if (csv && i % 1000 == 0) {
      const MassProperties p = mm.properties(cfg, y.prop);
      const Vec3 hb = rotate(y.q, Vec3{p.ix * y.w.x, p.it * y.w.y, p.it * y.w.z});
      csv->row({y.t, y.prop[0], y.w.x, y.w.y, y.w.z, hb.x, hb.y, hb.z, y.aux.x, y.aux.y, y.aux.z, rel});
    }
  }
  r.final_rel = norm(total_h(y) - h0) / r.h0;
  r.t_end = y.t;
  return r;
}
}  // namespace

bool test_j1(const std::filesystem::path& dir) {
  say("== J1: angular momentum conservation of a burning, spinning body (SPEC 10) ==");
  VehicleSpec v = rocket_a();
  v.stages[0].exit_radius_override = 0.0;  // R_e = 0
  const Vec3 w0{0.5, 0.2, 0.0};            // roll 0.5 rad/s, pitch 0.2 rad/s
  const double t_end = 150.0, dt = 1e-3;
  say("Body: rocket A full stack, stage-1 vacuum thrust on (mdot %.3f kg/s), gimbal 0, R_e = 0, "
      "no gravity or air. w0 = (%.2f, %.2f, %.2f) rad/s (roll, pitch, yaw), %.0f s of the %.1f s burn, "
      "RK4 %.0f ms.",
      v.stages[0].thrust_vac / (v.stages[0].isp_vac * kG0), w0.x, w0.y, w0.z, t_end,
      v.stages[0].prop_mass / (v.stages[0].thrust_vac / (v.stages[0].isp_vac * kG0)), dt * 1e3);
  say("Fixed point O = the body's CG with translation removed (rotation about the CG does not "
      "depend on translation; free translation would also need the omitted mass-flow Coriolis "
      "force, see RESULTS). H = R I w + sum over exhaust of dm (r_e x v_ex) (integrated with the state).");
  Csv csv(dir / "j1_conservation.csv",
          "t_s,prop_kg,wx,wy,wz,hbody_x,hbody_y,hbody_z,hex_x,hex_y,hex_z,rel_err");
  const J1Result r = run_j1(v, w0, t_end, dt, {}, &csv);
  const J1Result nid = run_j1(v, w0, t_end, dt, {true, false}, nullptr);
  const J1Result njet = run_j1(v, w0, t_end, dt, {false, true}, nullptr);
  const J1Result coarse = run_j1(v, w0, t_end, 4e-3, {}, nullptr);
  // the negative controls must break the 1e-8 criterion by far (else the test is blunt)
  const bool neg_ok = nid.max_rel > 1e-4 && njet.max_rel > 1e-4;
  const bool ok = r.max_rel <= 1e-8 && neg_ok;
  say("|H(0)| = %.6g kg m2/s; max |H(t) - H(0)| / |H(0)| = %.2e (end %.2e) (criterion 1e-8)", r.h0, r.max_rel,
      r.final_rel);
  say("Negative controls (same run without one term, must exceed 1e-4): without -Idot w: %.2e; without the jet "
      "term -mdot r_e x (w x r_e): %.2e -> %s. RK4 at 4 ms: %.2e.",
      nid.max_rel, njet.max_rel, neg_ok ? "both fail as they must" : "A CONTROL DID NOT FAIL", coarse.max_rel);
  say("J1 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ J2
bool test_j2(const std::filesystem::path& dir) {
  say("== J2: jet damping of a uniform cylinder burning axially (liquid level falls) ==");
  VehicleSpec v;
  v.name = "J2";
  v.diameter = 2.0;
  v.fairing_length = 0;
  const double R = 1.0, S = kPi * R * R, L = 10.0;
  const double re = 0.6;  // exit radius [m]
  v.stages = {{"cylinder", L, 0.0, v.prop_density * S * L, 2.0e5, 300.0, 0.0, 0.0, re}};
  const MassModel mm(v);
  const Configuration cfg{0, true};
  const double mdot = v.stages[0].thrust_vac / (v.stages[0].isp_vac * kG0);
  const double m0 = v.stages[0].prop_mass;
  const double t_end = 0.9 * m0 / mdot;  // stop with 10% left
  say("Body: solid cylinder R %.1f m, h0 %.1f m, %.0f kg, no structure, nozzle exit at the lower "
      "end (R_e %.2f m), mdot %.3f kg/s, pure pitch w0 = 0.1 rad/s, %.1f s.",
      R, L, m0, re, mdot, t_end);
  say("Analytic: removing a disc at the top gives Idot_t = -mdot (R^2/4 + (h/2)^2); jet terms "
      "mdot ((h/2)^2 + R_e^2/4). Net c = mdot (R_e^2 - R^2)/4 (independent of h). Closed-form "
      "q(m)/q0 = (m/m0)^(a-1) ((3R^2+h^2)/(3R^2+h0^2))^((1-a)/2), a = R_e^2/R^2.");
  State y;
  y.w = {0, 0.1, 0};
  y.prop[0] = m0;
  const double c_an = mdot * (re * re - R * R) / 4.0;
  double max_c = 0, max_q = 0;
  auto coeff = [&](const State& s) {  // the function the gain design and the margins use
    const MassProperties p = mm.properties(cfg, s.prop);
    const double le = mm.exit_station(cfg) - p.s_cg;
    return mass_flow_pitch_damping(mdot, p.dit_dmp, le, re);
  };
  auto deriv = [&](const State& s) {
    StateDot d;
    const MassProperties p = mm.properties(cfg, s.prop);
    RotationTerms rt;
    rt.inertia = {p.ix, p.it, p.it};
    rt.inertia_dot = {-mdot * p.dix_dmp, -mdot * p.dit_dmp, -mdot * p.dit_dmp};
    rt.mdot = mdot;
    rt.r_exit = {p.s_cg - mm.exit_station(cfg), 0, 0};
    rt.exit_radius = re;
    d.w = angular_acceleration(s.w, {0, 0, 0}, rt);
    d.q = quaternion_rate(s.q, s.w);
    d.prop[0] = -mdot;
    return d;
  };
  Csv csv(dir / "j2_cylinder.csv", "t_s,mass_kg,h_m,c_code,c_analytic,q_sim,q_closed_form,rel_err_q");
  const double a = re * re / (R * R), h0 = L;
  auto q_closed = [&](double m) {
    const double h = m / (v.prop_density * S);
    return 0.1 * std::pow(m / m0, a - 1.0) * std::pow((3 * R * R + h * h) / (3 * R * R + h0 * h0), 0.5 * (1.0 - a));
  };
  const double dt = 1e-3;
  const long n = std::lround(t_end / dt);
  for (long i = 0; i <= n; ++i) {
    if (i > 0) {
      const StateDot k1 = deriv(y);
      const StateDot k2 = deriv(advance(y, k1, dt / 2));
      const StateDot k3 = deriv(advance(y, k2, dt / 2));
      const StateDot k4 = deriv(advance(y, k3, dt));
      y = advance(y, combine4(k1, k2, k3, k4), dt);
      y.q = normalized(y.q);
    }
    const double c = coeff(y);
    max_c = max_keep_nan(max_c, std::fabs(c - c_an) / (mdot * R * R / 4.0));
    const double qc = q_closed(y.prop[0]);
    const double eq = std::fabs(y.w.y - qc) / qc;
    max_q = max_keep_nan(max_q, eq);
    if (i % 2000 == 0) csv.row({y.t, y.prop[0], y.prop[0] / (v.prop_density * S), c, c_an, y.w.y, qc, eq});
  }
  const bool ok = max_c < 1e-9 && max_q < 1e-9;
  say("Coefficient c = Idot_t + mdot (l_e^2 + R_e^2/4): analytic %.6g kg m2/s; max |code - analytic| / "
      "(mdot R^2/4) = %.1e. q(t): end q/q0 sim %.9f, closed form %.9f, max rel diff %.1e. %s "
      "(criterion 1e-9)",
      c_an, max_c, y.w.y / 0.1, q_closed(y.prop[0]) / 0.1, max_q, verdict(ok));
  say("J2 %s", verdict(ok));
  say("");
  return ok;
}

}  // namespace fts::d3

namespace fts::d3 {
bool test_j1b(const std::filesystem::path& dir) {
  say("== J1b: as J1 with a finite nozzle exit (R_e > 0); the ledger also books each exhausted disc's own "
      "angular momentum dm diag(R_e^2/2, R_e^2/4, R_e^2/4) w (SPEC 10) ==");
  VehicleSpec v = rocket_a();
  const double re = 0.6;  // [m], below the body radius 0.7 m
  v.stages[0].exit_radius_override = re;
  const Vec3 w0{0.5, 0.2, 0.0};
  const double t_end = 150.0, dt = 1e-3;
  J1Options o;
  o.exit_radius = re;
  Csv csv(dir / "j1b_conservation.csv",
          "t_s,prop_kg,wx,wy,wz,hbody_x,hbody_y,hbody_z,hex_x,hex_y,hex_z,rel_err");
  const J1Result r = run_j1(v, w0, t_end, dt, o, &csv);
  J1Options nd = o;
  nd.disc_ledger = false;
  const J1Result rn = run_j1(v, w0, t_end, dt, nd, nullptr);
  const bool neg_ok = rn.max_rel > 1e-4;
  const bool ok = r.max_rel <= 1e-8 && neg_ok;
  say("Rocket A full stack, R_e %.2f m, w0 = (%.2f, %.2f, %.2f) rad/s, %.0f s, RK4 %.0f ms: |H(0)| %.6g, max rel "
      "error %.2e (end %.2e) (criterion 1e-8)",
      re, w0.x, w0.y, w0.z, t_end, dt * 1e3, r.h0, r.max_rel, r.final_rel);
  say("Negative control (must exceed 1e-4): same run with the disc term left out of the ledger: %.2e (the "
      "exit-plane term of the equation is then unmatched) -> %s.",
      rn.max_rel, neg_ok ? "fails as it must" : "THE CONTROL DID NOT FAIL");
  say("J1b %s", verdict(ok));
  say("");
  return ok;
}
}  // namespace fts::d3
