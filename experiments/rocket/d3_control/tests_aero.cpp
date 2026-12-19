// A0 (no rotation = decision 0005), A1 (slender-body rotary derivatives vs Sacks closed
// forms, TN D-859 comparison), A2 (viscous crossflow pitch damping vs the derived formula).
#include <algorithm>
#include <cmath>
#include <numbers>

#include "aero_dist.hpp"
#include "mass_model.hpp"
#include "report.hpp"
#include "tests.hpp"

namespace fts::d3 {

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kPi / 180.0;
using fts::d2::AeroGeometry;
using fts::d2::NoseShape;

AeroGeometry stack_geometry(const VehicleSpec& v) {
  AeroGeometry g;
  g.diameter = v.diameter;
  g.length = v.full_length();
  g.nose_length = v.fairing_length;
  g.nose_shape = NoseShape::TangentOgive;
  g.nozzle_exit_area = nozzle_exit_area(v, 0);
  return g;
}

// NASA TN D-859 body (R§4.1): parabolic-arc nose R(x) = (x/90)(30 - x) in, 0 <= x <= 15 in,
// cylinder to 50 in, D = 5 in. Nose given as `points` samples (NoseShape::Tabulated).
AeroGeometry tnd859_geometry(int points) {
  const double in = 0.0254;
  AeroGeometry g;
  g.diameter = 5.0 * in;
  g.length = 50.0 * in;
  g.nose_length = 15.0 * in;
  g.nose_shape = NoseShape::Tabulated;
  for (int i = 0; i < points; ++i) {
    const double x = 15.0 * i / (points - 1);
    g.nose_profile.push_back({x * in, x / 90.0 * (30.0 - x) * in});
  }
  return g;
}

// Midpoint-rule integrals of a radius function on [0, L] (independent of the model's
// Gauss-Legendre nodes).
struct BodyIntegrals {
  double vol = 0, x_vol = 0, i2 = 0;  // i2 = int r (s - s_ref)^2 ds
};
template <class F>
BodyIntegrals integrate_body(F radius, double L, double s_ref) {
  BodyIntegrals b;
  const int n = 400000;
  double m1 = 0;
  for (int i = 0; i < n; ++i) {
    const double s = (i + 0.5) * L / n, ds = L / n;
    const double r = radius(s);
    b.vol += kPi * r * r * ds;
    m1 += kPi * r * r * s * ds;
    b.i2 += r * (s - s_ref) * (s - s_ref) * ds;
  }
  b.x_vol = m1 / b.vol;
  return b;
}

FlowState pitch_flow(double V, double alpha, double rho, double a, double T, double s_cg) {
  FlowState f;
  f.v_rel = {V * std::cos(alpha), 0.0, V * std::sin(alpha)};
  f.density = rho;
  f.sound_speed = a;
  f.temperature = T;
  f.s_cg = s_cg;
  return f;
}

double rel(double a, double b) { return std::fabs(a - b) / std::max(std::fabs(b), 1e-300); }
}  // namespace

// ------------------------------------------------------------------ A0
bool test_a0(const std::filesystem::path& dir) {
  say("== A0: no rotation, no alpha-dot: CN and x_cp equal decision 0005 evaluate() ==");
  const double machs[] = {0, 0.3, 0.5, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.5, 2, 3, 5, 7, 10, 15, 20, 25};
  const double alphas[] = {0, 0.1, 0.5, 1, 2, 2.5, 3, 4, 5, 7, 10, 12.5, 15};
  const double rhos[] = {1.2, 0.05, 1e-4};  // spans Re_L ~ 1e5..1e10 with the Mach range
  Csv csv(dir / "a0_no_rotation.csv",
          "rocket,mach,alpha_deg,rho,reynolds_L,cn_dist,cn_d2,xcp_dist_m,xcp_d2_m,rel_cn,rel_xcp,"
          "out_of_plane_rel");
  double worst_cn = 0, worst_x = 0, worst_plane = 0;
  long count = 0;
  for (const VehicleSpec& v : {rocket_a(), rocket_b()}) {
    const DistributedAero aero(stack_geometry(v));
    const fts::d2::AeroModel& m = aero.model();
    const double S = aero.reference_area(), T = 250.0, a = std::sqrt(1.4 * 287.05 * T);
    say("Rocket %s: %zu nodes; volume %.6f m3 (D2 %.6f), planform %.6f m2 (D2 %.6f), centroid %.6f m "
        "(D2 %.6f)",
        v.name.c_str(), aero.node_count(), aero.volume(), m.derived().body_volume, aero.planform_area(),
        m.derived().body_planform_area, aero.planform_centroid(), m.derived().body_planform_centroid);
    for (double M : machs) {
      for (double ad : alphas) {
        for (double rho : rhos) {
          const double V = std::max(M, 1e-3) * a;
          FlowState f = pitch_flow(V, ad * kDeg, rho, a, T, 0.0);  // moments about the nose
          AeroTerms t;
          t.added_mass = false;
          const AeroLoads l = aero.loads(f, {}, t);
          const double cn = -l.force.z / (l.q_inf * S);
          const auto c = m.evaluate(l.mach, l.alpha, l.reynolds_L, false, T);
          double xcp = c.xcp_m, rc = 0, rx = 0;
          if (ad > 0) {
            xcp = -l.moment.y / (-l.force.z);
            rc = rel(cn, c.cn);
            rx = rel(xcp, c.xcp_m);
          } else {
            rc = std::fabs(cn);  // both zero
          }
          // Same flow rotated 30 deg about the body axis: |N| must not change.
          FlowState g = f;
          g.v_rel = {f.v_rel.x, f.v_rel.z * std::sin(30 * kDeg), f.v_rel.z * std::cos(30 * kDeg)};
          const AeroLoads l2 = aero.loads(g, {}, t);
          const double n1 = std::hypot(l.force.y, l.force.z), n2 = std::hypot(l2.force.y, l2.force.z);
          const double rp = ad > 0 ? rel(n2, n1) : 0.0;
          worst_cn = max_keep_nan(worst_cn, rc);
          worst_x = max_keep_nan(worst_x, rx);
          worst_plane = max_keep_nan(worst_plane, rp);
          ++count;
          csv.row({M, ad, rho, l.reynolds_L, cn, c.cn, xcp, c.xcp_m, rc, rx, rp}, v.name);
        }
      }
    }
  }
  const bool ok = worst_cn <= 1e-9 && worst_x <= 1e-9;
  say("%ld points (M 0-25, alpha 0-15 deg, three densities, A and B): max rel diff CN %.1e, x_cp "
      "%.1e; flow plane rotated 30 deg about the axis: max rel change of |N| %.1e. %s (criterion 1e-9)",
      count, worst_cn, worst_x, worst_plane, verdict(ok));
  say("A0 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ A1
namespace {
struct Derivs {
  double cnq, cmq, cnad, cmad, cma;
};

// Numerical derivatives at alpha = 0 (S_r = base area, l_r = D, rates normalised by l_r/V).
Derivs numerical_derivs(const DistributedAero& aero, double s_cg, const AeroTerms& t) {
  const double V = 300.0, rho = 1.0, a = 340.0, T = 288.15;
  const double S = aero.reference_area(), lr = aero.model().geometry().diameter;
  const double h = 1e-6;  // q l_r / V and alpha-dot l_r / V
  auto coeffs = [&](const FlowState& f) {
    const AeroLoads l = aero.loads(f, {}, t);
    const double q = 0.5 * rho * V * V;
    return std::pair<double, double>{-l.force.z / (q * S), l.moment.y / (q * S * lr)};
  };
  Derivs d{};
  FlowState f = pitch_flow(V, 0.0, rho, a, T, s_cg);
  f.w_rel = {0, h * V / lr, 0};
  auto p = coeffs(f);
  f.w_rel = {0, -h * V / lr, 0};
  auto m = coeffs(f);
  d.cnq = (p.first - m.first) / (2 * h);
  d.cmq = (p.second - m.second) / (2 * h);
  f = pitch_flow(V, 0.0, rho, a, T, s_cg);
  f.vdot_rel = {0, 0, V * h * V / lr};  // alpha-dot = h V / l_r -> v_z' = V alpha-dot
  p = coeffs(f);
  f.vdot_rel = {0, 0, -V * h * V / lr};
  m = coeffs(f);
  d.cnad = (p.first - m.first) / (2 * h);
  d.cmad = (p.second - m.second) / (2 * h);
  p = coeffs(pitch_flow(V, h, rho, a, T, s_cg));
  m = coeffs(pitch_flow(V, -h, rho, a, T, s_cg));
  d.cma = (p.second - m.second) / (2 * h);
  return d;
}

// Sacks closed forms (R§1.5), S_r = S_b, l_r = D.
Derivs sacks(double L, double D, double vol, double x_vol, double x_m) {
  const double S = kPi * D * D / 4.0;
  Derivs d{};
  d.cnq = 2.0 * (L - x_m) / D;
  d.cmq = -(2.0 / (S * D * D)) * (S * (L - x_m) * (L - x_m) - vol * (x_vol - x_m));
  d.cnad = 2.0 * vol / (S * D);
  d.cmad = -(2.0 / (S * D * D)) * vol * (x_vol - x_m);
  d.cma = -(2.0 / (S * D)) * (S * (L - x_m) - vol);
  return d;
}

double worst_of(const Derivs& a, const Derivs& b) {
  return max_keep_nan({rel(a.cnq, b.cnq), rel(a.cmq, b.cmq), rel(a.cnad, b.cnad), rel(a.cmad, b.cmad),
                   rel(a.cma, b.cma)});
}
}  // namespace

bool test_a1(const std::filesystem::path& dir) {
  say("== A1: slender-body rotary derivatives (potential + added-mass terms) vs Sacks closed forms ==");
  say("Numerical central differences at alpha = 0, q l_r/V = +-1e-6, alpha-dot l_r/V = +-1e-6; "
      "S_r = base area, l_r = D, rates normalised by l_r/V (no factor 2). Closed-form inputs V, x_V "
      "from an independent 4e5-slice midpoint integration of the same contour.");
  Csv csv(dir / "a1_rotary_derivatives.csv",
          "case,x_m_m,cnq,cnq_sacks,cmq,cmq_sacks,cnad,cnad_sacks,cmad,cmad_sacks,cma,cma_sacks,"
          "max_rel_diff,viscous_only_cmq,viscous_only_cnq");
  double worst = 0;
  AeroTerms t;
  t.viscous = false;
  t.axial = false;
  AeroTerms tv;
  tv.potential = false;
  tv.added_mass = false;
  tv.axial = false;
  for (const VehicleSpec& v : {rocket_a(), rocket_b()}) {
    const MassModel mm(v);
    const DistributedAero aero(stack_geometry(v));
    for (int st = 0; st < 2; ++st) {
      PropArray prop{};
      for (int k = 0; k < v.n_stages(); ++k) prop[k] = v.stages[k].prop_mass;
      if (st == 1) prop[0] = 0;
      const double xm = mm.properties({0, true}, prop).s_cg;
      const BodyIntegrals bi = integrate_body([&](double s) { return aero.radius_at(s); }, aero.length(), xm);
      const Derivs n = numerical_derivs(aero, xm, t);
      const Derivs c = sacks(aero.length(), v.diameter, bi.vol, bi.x_vol, xm);
      const Derivs nv = numerical_derivs(aero, xm, tv);
      const double w = worst_of(n, c);
      worst = max_keep_nan(worst, w);
      say("  %s %-15s x_m %.4f m: CNq %.6f (%.6f) Cmq %.5f (%.5f) CNad %.6f (%.6f) Cmad %.5f (%.5f) "
          "Cma %.5f (%.5f) | Cmq+Cmad %.4f (%.4f) | max rel diff %.1e",
          v.name.c_str(), st == 0 ? "lift-off" : "stage-1 burnout", xm, n.cnq, c.cnq, n.cmq, c.cmq, n.cnad,
          c.cnad, n.cmad, c.cmad, n.cma, c.cma, n.cmq + n.cmad, c.cmq + c.cmad, w);
      say("      viscous term alone at alpha = 0: Cmq %.2e, CNq %.2e (no linear term; O(q) remainder)",
          nv.cmq, nv.cnq);
      csv.row({xm, n.cnq, c.cnq, n.cmq, c.cmq, n.cnad, c.cnad, n.cmad, c.cmad, n.cma, c.cma, w, nv.cmq, nv.cnq},
              v.name + (st == 0 ? "_liftoff" : "_burnout"));
    }
  }
  // TN D-859
  const int pts = 61;
  const DistributedAero body(tnd859_geometry(pts));
  const double in = 0.0254, L = 50 * in, D = 5 * in;
  const double v_exact = kPi * 268.75 * in * in * in, xv_exact = 7625.0 / 268.75 * in;
  say("TN D-859 body (parabolic-arc nose 3D, L/D 10; nose from %d samples, PCHIP): model volume "
      "%.6f in3 (exact parabola 844.3030), volume centroid %.5f in (exact 28.37209)",
      pts, body.volume() / (in * in * in), body.volume_centroid() / in);
  // Measured -(Cmq + Cmad) and Cma (R§4.1, figure readings +-1 and +-0.05)
  const double meas_mach[] = {1.1, 1.2, 1.6, 2.0, 2.4};
  const double meas_damp[3][5] = {{64.5, 58.3, -1, -1, -1}, {48.1, 40.3, 68.5, 76.6, 89.6}, {30.0, 20.1, 62.3, 60.4, 71.5}};
  const double meas_cma[3][5] = {{5.40, 5.28, -1, -1, -1}, {7.37, 7.48, 8.09, 8.79, 9.18}, {9.22, 9.50, 11.80, 12.51, 12.49}};
  Csv tn(dir / "a1_tnd859.csv",
         "b_over_l,cmq,cmad,cmq_plus_cmad,closed_form_sum,closed_form_exact_parabola_sum,cma,cma_closed,"
         "mach,measured_minus_sum,measured_cma,model_over_measured");
  const double bl[] = {0.4, 0.5, 0.6};
  for (int i = 0; i < 3; ++i) {
    const double xm = bl[i] * L;
    const BodyIntegrals bi = integrate_body([&](double s) { return body.radius_at(s); }, L, xm);
    const Derivs n = numerical_derivs(body, xm, t);
    const Derivs c = sacks(L, D, bi.vol, bi.x_vol, xm);
    const Derivs ce = sacks(L, D, v_exact, xv_exact, xm);
    const double w = worst_of(n, c);
    worst = max_keep_nan(worst, w);
    std::string line;
    for (int k = 0; k < 5; ++k) {
      if (meas_damp[i][k] < 0) continue;
      char b[96];
      std::snprintf(b, sizeof b, " M%.1f %.1f/%.2f", meas_mach[k], meas_damp[i][k], meas_cma[i][k]);
      line += b;
      tn.row({bl[i], n.cmq, n.cmad, n.cmq + n.cmad, c.cmq + c.cmad, ce.cmq + ce.cmad, n.cma, c.cma, meas_mach[k],
              meas_damp[i][k], meas_cma[i][k], -(n.cmq + n.cmad) / meas_damp[i][k]});
    }
    say("  b/l %.1f: Cmq %.3f Cmad %.3f, -(Cmq+Cmad) model %.3f (closed form %.3f; exact parabola %.3f), "
        "Cma %.3f (closed %.3f), max rel diff %.1e | measured -(Cmq+Cmad)/Cma:%s",
        bl[i], n.cmq, n.cmad, -(n.cmq + n.cmad), -(c.cmq + c.cmad), -(ce.cmq + ce.cmad), n.cma, c.cma, w,
        line.c_str());
  }
  const bool ok = worst <= 1e-6;
  say("A1 closed-form agreement: max rel diff %.1e. %s (criterion 1e-6). Measured values are reported "
      "only (slender-body theory has no Mach dependence).",
      worst, verdict(ok));
  say("A1 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------------------------------------ A2
bool test_a2(const std::filesystem::path& dir) {
  say("== A2: viscous-crossflow pitch damping Cmq,visc (alpha 1, 2, 5 deg) (SPEC 4.3, 10) ==");
  say("Criteria: (a) the model equals the q-derivative of the SPEC 4.2 term within 1e-6 relative; (b) with the "
      "figure-1-only Cdn (crossflow_reynolds_effect = false) the model equals the R§2.3 formula x cos^2(alpha) within "
      "2 %% for every row. Reported, not judged: model / R§2.3 for the reference option (Cdn depends on the crossflow "
      "Reynolds number).");
  say("Exact derivative of this model's term: Cmq,visc = -(2 f'(alpha) cos(alpha) / (S D^2)) int r (s - "
      "x_m)^2 ds, f = eta(M sin a) Cdn(M sin a, Re_L (D/L) sin a) sin^2 a (f' by central difference "
      "of the decision-0005 functions, the integral by an independent midpoint rule). R§2.3 form: "
      "-(4 eta Cdn sin(alpha) / (S D^2)) int r (s - x_m)^2 ds (eta, Cdn constant, no cos^2).");
  Csv csv(dir / "a2_viscous_damping.csv",
          "case,option,mach,reynolds_L,alpha_deg,cmq_visc_model,cmq_visc_exact_formula,rel_diff,"
          "cmq_visc_r23,ratio_model_to_r23,eta,cdn,cmq_slender_sum,ratio_model_to_r23_cos2");
  double worst = 0, worst_b = 0;
  double ref_lo[3] = {1e9, 1e9, 1e9}, ref_hi[3] = {0, 0, 0};  // reference option: model / R§2.3 per alpha
  AeroTerms tv;
  tv.potential = false;
  tv.added_mass = false;
  tv.axial = false;
  for (const VehicleSpec& v : {rocket_a(), rocket_b()}) {
    const MassModel mm(v);
    for (int opt = 0; opt < 2; ++opt) {
      fts::d2::AeroOptions o;
      o.crossflow_reynolds_effect = (opt == 0);
      const DistributedAero aero(stack_geometry(v), o);
      const fts::d2::AeroModel& m = aero.model();
      const double L = aero.length(), D = v.diameter, S = aero.reference_area();
      for (int st = 0; st < 2; ++st) {
        PropArray prop{};
        for (int k = 0; k < v.n_stages(); ++k) prop[k] = v.stages[k].prop_mass;
        if (st == 1) prop[0] = 0;
        const double xm = mm.properties({0, true}, prop).s_cg;
        const BodyIntegrals bi = integrate_body([&](double s) { return aero.radius_at(s); }, L, xm);
        const Derivs slender = sacks(L, D, bi.vol, bi.x_vol, xm);
        for (double M : {0.5, 2.0}) {
          const double T = 250.0, a = std::sqrt(1.4 * 287.05 * T), V = M * a, reL = 1e8;
          const double rho = reL * fts::d2::sutherland_viscosity(T) / (V * L);
          for (double ad : {1.0, 2.0, 5.0}) {
            const double al = ad * kDeg, h = 1e-6;
            FlowState f = pitch_flow(V, al, rho, a, T, xm);
            f.w_rel = {0, h * V / D, 0};
            const double q = 0.5 * rho * V * V;
            const double cp = aero.loads(f, {}, tv).moment.y / (q * S * D);
            f.w_rel = {0, -h * V / D, 0};
            const double cm = aero.loads(f, {}, tv).moment.y / (q * S * D);
            const double cmq = (cp - cm) / (2 * h);
            auto fa = [&](double x) {
              const double sa = std::sin(x), mn = M * sa;
              return m.eta(mn) * m.crossflow_cdn(mn, reL * (D / L) * sa) * sa * sa;
            };
            const double dh = 1e-7;
            const double fp = (fa(al + dh) - fa(al - dh)) / (2 * dh);
            const double exact = -(2.0 * fp * std::cos(al) / (S * D * D)) * bi.i2;
            const double mn = M * std::sin(al);
            const double eta = m.eta(mn), cdn = m.crossflow_cdn(mn, reL * (D / L) * std::sin(al));
            const double r23 = -(4.0 * eta * cdn * std::sin(al) / (S * D * D)) * bi.i2;
            const double rd = rel(cmq, exact);
            worst = max_keep_nan(worst, rd);
            const double r23c = cmq / (r23 * std::cos(al) * std::cos(al));
            if (opt == 1) worst_b = max_keep_nan(worst_b, std::fabs(r23c - 1.0));
            if (opt == 0) {
              const int ai = ad == 1.0 ? 0 : (ad == 2.0 ? 1 : 2);
              ref_lo[ai] = std::min(ref_lo[ai], cmq / r23);
              ref_hi[ai] = std::max(ref_hi[ai], cmq / r23);
            }
            say("  %s %-8s %-6s M %.1f alpha %.0f: Cmq,visc model %.4f, exact formula %.4f (rel %.1e), "
                "R§2.3 %.4f (model/R§2.3 %.3f, model/(R§2.3 cos^2) %.4f; eta %.3f, Cdn %.3f) | slender Cmq+Cmad %.2f",
                v.name.c_str(), st == 0 ? "lift-off" : "burnout", opt == 0 ? "Re-eff" : "fig1", M, ad, cmq, exact,
                rd, r23, cmq / r23, r23c, eta, cdn, slender.cmq + slender.cmad);
            csv.row({static_cast<double>(opt), M, reL, ad, cmq, exact, rd, r23, cmq / r23, eta, cdn,
                     slender.cmq + slender.cmad, r23c},
                    v.name + (st == 0 ? "_liftoff" : "_burnout"));
          }
        }
      }
    }
  }
  const bool ok_a = worst <= 1e-6, ok_b = worst_b <= 0.02;
  const bool ok = ok_a && ok_b;
  say("A2 (a): model vs the q-derivative of the SPEC 4.2 term: max rel diff %.1e (criterion 1e-6) -> %s", worst,
      verdict(ok_a));
  say("A2 (b): figure-1-only Cdn, model vs R§2.3 x cos^2(alpha): max |ratio - 1| %.2e (criterion 0.02) -> %s",
      worst_b, verdict(ok_b));
  say("A2 reported: reference option (Cdn with the crossflow Reynolds effect), model / R§2.3 at alpha 1 deg "
      "%.3f-%.3f, 2 deg %.3f-%.3f, 5 deg %.3f-%.3f",
      ref_lo[0], ref_hi[0], ref_lo[1], ref_hi[1], ref_lo[2], ref_hi[2]);
  say("A2 %s", verdict(ok));
  say("");
  return ok;
}

}  // namespace fts::d3
