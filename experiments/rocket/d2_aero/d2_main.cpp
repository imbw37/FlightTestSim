// D2 validation program: runs V1-V8 of MODEL.md section 6, prints a summary and writes
// CSV tables into a results directory.
//
//   d2_aero [results_dir] [--skip-v5]
//
// Default results_dir: "results" under this target's build directory, so a bare run does
// not overwrite the committed files. To regenerate them, pass
// experiments/rocket/d2_aero/results explicitly.
//
// Everything except the V6 timings is deterministic.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <numbers>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "aero_model.hpp"
#include "taylor_maccoll.hpp"

#ifndef D2_RESULTS_DIR
#define D2_RESULTS_DIR "results"
#endif

namespace fs = std::filesystem;
using namespace fts::d2;

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kDeg = kRadPerDeg;

// ------------------------------------ output -------------------------------------------
std::string g_summary;

void say(const char* fmt, ...) {
  char buf[4096];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  std::fputs(buf, stdout);
  std::fputc('\n', stdout);
  g_summary += buf;
  g_summary += '\n';
}

class Csv {
 public:
  Csv(const fs::path& path, const std::string& header) : out_(path) {
    if (!out_) throw std::runtime_error("cannot write " + path.string());
    out_ << header << '\n';
  }
  void row(const std::vector<double>& v, const std::string& prefix = "") {
    out_ << prefix;
    for (std::size_t i = 0; i < v.size(); ++i) {
      char buf[64];
      std::snprintf(buf, sizeof buf, "%.10g", v[i]);
      out_ << (i || !prefix.empty() ? "," : "") << buf;
    }
    out_ << '\n';
  }

 private:
  std::ofstream out_;
};

const char* verdict(bool ok) { return ok ? "PASS" : "FAIL"; }

// ------------------------------------ shapes -------------------------------------------
struct Stage {
  const char* name;
  double length, dry, prop;
};

struct Rocket {
  const char* name;
  double diameter;
  std::vector<Stage> stack;  // top (fairing + payload) to bottom (stage 1)
  double thrust_vac, isp_vac, isp_sl;  // stage 1 engine
  double length() const {
    double l = 0;
    for (const auto& s : stack) l += s.length;
    return l;
  }
  AeroGeometry geometry() const {
    AeroGeometry g;
    g.diameter = diameter;
    g.length = length();
    g.nose_length = stack.front().length;  // whole fairing is the tangent ogive [가정]
    g.nose_shape = NoseShape::TangentOgive;
    g.nozzle_exit_area = nozzle_exit_area_from_thrust(thrust_vac, isp_vac, isp_sl);
    return g;
  }
};

// Decision 0004. Payloads 300 kg (A) and 5 t (B, LEO) reproduce the lift-off masses
// 19.03 t and 179.2 t. The fairing row carries fairing + payload mass.
Rocket rocket_a() {
  return {"A", 1.4, {{"fairing+payload", 3.0, 120 + 300, 0}, {"stage 2", 3.2, 260, 2600},
                     {"stage 1", 11.6, 1250, 14500}},
          286e3, 312, 285};
}
Rocket rocket_b() {
  return {"B", 3.0, {{"fairing+payload", 8.0, 900 + 5000, 0}, {"stage 3", 2.9, 700, 6000},
                     {"stage 2", 7.6, 2600, 30000}, {"stage 1", 22.0, 9000, 125000}},
          2600e3, 312, 285};
}

// Hart RM L52E06: fineness-11 body, D = 5.0 in, L = 55.06 in. Nose contour from table I
// (stations and radii in inches, read directly from the report): not a tangent ogive.
AeroGeometry hart_body() {
  const double in = 0.0254;
  const double st[] = {0, 1.00, 2.00, 3.00, 4.25, 5.00, 7.50, 10.00, 12.50, 15.00, 17.50};
  const double rad[] = {0, 0.25, 0.48, 0.71, 0.99, 1.15, 1.58, 1.96, 2.26, 2.44, 2.50};
  AeroGeometry g;
  g.diameter = 5.0 * in;
  g.length = 55.06 * in;
  g.nose_length = 17.50 * in;
  g.nose_shape = NoseShape::Tabulated;
  for (std::size_t i = 0; i < std::size(st); ++i) g.nose_profile.push_back({st[i] * in, rad[i] * in});
  return g;
}

// Tangent-ogive approximation of the same nose used in the first run (commit 9e40c85).
AeroGeometry hart_body_tangent_ogive() {
  AeroGeometry g = hart_body();
  g.nose_shape = NoseShape::TangentOgive;
  g.nose_profile.clear();
  return g;
}

AeroGeometry nose_only(NoseShape shape, double fineness) {
  AeroGeometry g;
  g.diameter = 1.0;
  g.nose_length = fineness;
  g.length = fineness;
  g.nose_shape = shape;
  return g;
}

// Volume centroid of a tangent-ogive solid (from the tip), Gauss-Legendre 64.
double ogive_volume_centroid(double diameter, double nose_length) {
  const double R = 0.5 * diameter, Ln = nose_length;
  const double rho = (R * R + Ln * Ln) / (2.0 * R);
  double num = 0, den = 0;
  const int n = 2000;  // midpoint rule, smooth integrand
  for (int i = 0; i < n; ++i) {
    const double x = (i + 0.5) * Ln / n;
    const double r = std::sqrt(rho * rho - (Ln - x) * (Ln - x)) - (rho - R);
    num += x * r * r;
    den += r * r;
  }
  return num / den;
}

struct MassPoint {
  double mass, x_cg;
};

MassPoint centre_of_gravity(const Rocket& r, bool stage1_burnout, double fairing_cg_fraction) {
  double x0 = 0, m = 0, mx = 0;
  for (std::size_t i = 0; i < r.stack.size(); ++i) {
    const Stage& s = r.stack[i];
    double mass = s.dry + s.prop;
    if (stage1_burnout && i + 1 == r.stack.size()) mass = s.dry;
    const double xc = (i == 0) ? fairing_cg_fraction * s.length : x0 + 0.5 * s.length;
    m += mass;
    mx += mass * xc;
    x0 += s.length;
  }
  return {m, mx / m};
}

// ----------------------------------- checks --------------------------------------------
void checks(const fs::path& dir) {
  say("== Supporting checks (not V cases) ==");
  // Geometry: Jorgensen C1-C4 at f = 3 (REFERENCES 1.7)
  {
    AeroModel m(nose_only(NoseShape::TangentOgive, 3.0));
    const auto& d = m.derived();
    say("Geometry, tangent ogive f=3: Ap/d2 %.5f (ref 2.01107), V/d3 %.5f (1.26656), "
        "xc/d %.5f (1.87083), As/d2 %.5f (6.38722)",
        d.nose_planform_area, d.nose_volume, d.nose_planform_centroid, d.nose_wetted_area);
  }
  // Taylor-Maccoll at gamma 1.405 against the REFERENCES 6.A table
  {
    const double sig[] = {5, 7.5, 10, 12.5, 15, 20};
    const double mach[] = {1.5, 2, 3, 5, 10, 200};
    const double ref[6][6] = {{0.040, 0.077, 0.124, 0.178, 0.240, 0.387},
                              {0.034, 0.066, 0.105, 0.150, 0.202, 0.326},
                              {0.028, 0.055, 0.088, 0.127, 0.173, 0.284},
                              {0.023, 0.046, 0.075, 0.111, 0.154, 0.261},
                              {0.019, 0.039, 0.067, 0.102, 0.144, 0.249},
                              {0.016, 0.036, 0.063, 0.098, 0.140, 0.245}};
    double worst = 0;
    for (int i = 0; i < 6; ++i)
      for (int j = 0; j < 6; ++j)
        worst = std::max(worst, std::fabs(cone_flow(mach[i], sig[j] * kDeg, 1.405).cp - ref[i][j]));
    say("Taylor-Maccoll solver at gamma 1.405 vs REFERENCES 6.A (3-decimal TM table): max |diff| "
        "%.5f",
        worst);
    say("Cone attachment limit: M 1.5 -> %.2f deg, M 2 -> %.2f deg, M 3 -> %.2f deg (gamma 1.4)",
        max_cone_angle(1.5).cone_angle_rad / kDeg, max_cone_angle(2.0).cone_angle_rad / kDeg,
        max_cone_angle(3.0).cone_angle_rad / kDeg);
  }
  // T' ratio against REFERENCES 4.3 (R1 = 1e7, T1 = 392 R)
  {
    const double t1 = 392.0 / 1.8;
    const double mach[] = {0, 1, 2, 3, 5, 10};
    const double ref[] = {1.000, 0.927, 0.767, 0.608, 0.389, 0.177};
    Csv csv(dir / "check_friction_ratio.csv", "mach,cf_over_cfi_model,cf_over_cfi_ref");
    double worst = 0;
    std::string line = "Skin friction C_F/C_Fi (R1 1e7, T1 392 R):";
    for (int i = 0; i < 6; ++i) {
      const double r = skin_friction_compressible(1e7, mach[i], t1) / skin_friction_incompressible(1e7);
      worst = std::max(worst, std::fabs(r - ref[i]));
      csv.row({mach[i], r, ref[i]});
      char b[64];
      std::snprintf(b, sizeof b, " M%g %.3f", mach[i], r);
      line += b;
    }
    say("%s; max |diff| vs REFERENCES 4.3 = %.4f", line.c_str(), worst);
    say("  Kármán-Schoenherr Cf_i: Re 1e6 %.5f, 1e7 %.5f, 1e8 %.5f, 1e9 %.5f",
        skin_friction_incompressible(1e6), skin_friction_incompressible(1e7),
        skin_friction_incompressible(1e8), skin_friction_incompressible(1e9));
    say("  Sensitivity to the static temperature (Re 1e8): C_F(216.65 K)/C_F(288.15 K) at "
        "M 0.5 %.4f, M 2 %.4f, M 5 %.4f, M 10 %.4f, M 25 %.4f",
        skin_friction_compressible(1e8, 0.5, 216.65) / skin_friction_compressible(1e8, 0.5, 288.15),
        skin_friction_compressible(1e8, 2, 216.65) / skin_friction_compressible(1e8, 2, 288.15),
        skin_friction_compressible(1e8, 5, 216.65) / skin_friction_compressible(1e8, 5, 288.15),
        skin_friction_compressible(1e8, 10, 216.65) / skin_friction_compressible(1e8, 10, 288.15),
        skin_friction_compressible(1e8, 25, 216.65) / skin_friction_compressible(1e8, 25, 288.15));
  }
  // eta * Cdn against Jorgensen figure 5 (l/d = 12 curve)
  {
    const Pchip eta12 = eta_curve(12.0);
    const double mn[] = {0.47, 0.55, 0.62, 0.66, 0.72, 0.82, 0.88, 0.95, 1.03, 1.07, 1.13, 1.22, 1.35, 1.55, 1.78};
    const double fig5[] = {1.05, 1.16, 1.23, 1.27, 1.345, 1.55, 1.60, 1.515, 1.55, 1.61, 1.645, 1.60, 1.53, 1.47, 1.42};
    Csv csv(dir / "check_eta_cdn.csv", "mn,eta_ld12,cdn,eta_cdn_model,eta_cdn_fig5");
    double worst = 0;
    double worst_mn = 0;
    for (int i = 0; i < 15; ++i) {
      const double p = eta12(mn[i]) * crossflow_drag_coefficient(mn[i]);
      csv.row({mn[i], eta12(mn[i]), crossflow_drag_coefficient(mn[i]), p, fig5[i]});
      if (std::fabs(p - fig5[i]) > worst) {
        worst = std::fabs(p - fig5[i]);
        worst_mn = mn[i];
      }
    }
    say("eta*Cdn (l/d 12) vs Jorgensen figure 5 readings: max |diff| %.3f at Mn %.2f "
        "(figure-5 reading uncertainty 0.02-0.04)",
        worst, worst_mn);
    const Pchip eta10 = eta_curve(10.0);
    say("eta curve check vs figure 6 readings: l/d 10 at Mn 0.25/0.45/0.55 = %.3f/%.3f/%.3f "
        "(0.696/0.74/0.79), l/d 12 = %.3f/%.3f/%.3f (0.715/0.76/0.80)",
        eta10(0.25), eta10(0.45), eta10(0.55), eta12(0.25), eta12(0.45), eta12(0.55));
  }
  // Interference factors against REFERENCES 3.B
  {
    say("K_W(B) at r/s 0.1/0.5/0.9: %.3f/%.3f/%.3f (ref 1.077/1.450/1.886); K_B(W): %.3f/%.3f/%.3f "
        "(0.133/0.800/1.724)",
        interference_k_wb(0.1), interference_k_wb(0.5), interference_k_wb(0.9),
        interference_k_bw(0.1), interference_k_bw(0.5), interference_k_bw(0.9));
  }
  // Tabulated-nose path (used for the Hart contour): a cone and a tangent ogive (f 3,
  // 41 points) given as tables, against the analytic shapes
  {
    AeroGeometry tc = nose_only(NoseShape::Cone, 3.0);
    tc.nose_shape = NoseShape::Tabulated;
    tc.nose_profile = {{0.0, 0.0}, {3.0, 0.5}};
    AeroGeometry to = nose_only(NoseShape::TangentOgive, 3.0);
    to.nose_shape = NoseShape::Tabulated;
    const double rho = 9.25;  // arc radius / d for f = 3
    for (int k = 0; k <= 40; ++k) {
      const double x = 3.0 * k / 40.0;
      const double r = k == 40 ? 0.5 : std::sqrt(rho * rho - (3.0 - x) * (3.0 - x)) - (rho - 0.5);
      to.nose_profile.push_back({x, k == 0 ? 0.0 : r});
    }
    const AeroModel mc(nose_only(NoseShape::Cone, 3.0)), mtc(tc);
    const AeroModel mo(nose_only(NoseShape::TangentOgive, 3.0)), mto(to);
    double dc = 0, dog = 0;
    for (double m : {1.5, 2.0, 3.0, 5.0, 10.0, 25.0}) {
      dc = std::max(dc, std::fabs(mtc.nose_pressure_ca(m) - mc.nose_pressure_ca(m)));
      dog = std::max(dog, std::fabs(mto.nose_pressure_ca(m) - mo.nose_pressure_ca(m)));
    }
    for (double m : {1.1, 1.2, 1.3})  // transonic bridge (same M = 1 relation for ogives)
      dog = std::max(dog, std::fabs(mto.nose_pressure_ca(m) - mo.nose_pressure_ca(m)));
    say("Tabulated nose vs analytic (nose pressure CA0): cone (2 points) at M 1.5-25 max |diff| "
        "%.1e (below 1.5 the tabulated path uses the ogive M-1 relation by design); "
        "tangent ogive f 3 from 41 points at M 1.1-25 max |diff| %.1e (tip angle %.2f vs %.2f deg, Ap/d2 "
        "%.5f vs %.5f, V/d3 %.5f vs %.5f, As/d2 %.4f vs %.4f)",
        dc, dog, mto.derived().nose_tip_half_angle_rad / kDeg,
        mo.derived().nose_tip_half_angle_rad / kDeg, mto.derived().nose_planform_area,
        mo.derived().nose_planform_area, mto.derived().nose_volume, mo.derived().nose_volume,
        mto.derived().nose_wetted_area, mo.derived().nose_wetted_area);
  }
  // Hart nose (table I) against the tangent ogive f 3.5 used in the first run
  {
    const AeroGeometry h = hart_body();
    const double in = 0.0254, R = 2.5, rho = 3.5 * 3.5 * 5.0 + 0.25 * 5.0;  // inches
    std::string line = "Hart nose radius [in] table I vs tangent ogive f 3.5:";
    for (std::size_t i = 1; i + 1 < h.nose_profile.size(); ++i) {
      const double x = h.nose_profile[i].x / in;
      const double rt = std::sqrt(rho * rho - (17.5 - x) * (17.5 - x)) - (rho - R);
      char b[64];
      std::snprintf(b, sizeof b, " %.2f: %.2f/%.2f", x, h.nose_profile[i].r / in, rt);
      line += b;
    }
    say("%s", line.c_str());
  }
  // Crossflow Reynolds effect (MODEL.md 7.2): figure-2 ratio r(Re_n) and Mach fade w(Mn)
  {
    std::string line = "Figure 2 ratio r(Re_n) = Cdn/1.22:";
    Csv csv(dir / "check_crossflow_reynolds.csv", "re_n,ratio");
    for (double re : {1e5, 2e5, 2.5e5, 3e5, 3.5e5, 4e5, 4.5e5, 5e5, 7e5, 1e6, 2e6, 3e6, 5e6, 1e7, 3e7}) {
      char b[64];
      std::snprintf(b, sizeof b, " %.3g: %.3f", re, crossflow_reynolds_ratio(re));
      line += b;
    }
    for (int k = 0; k <= 300; ++k) {
      const double re = std::pow(10.0, 4.5 + 3.0 * k / 300.0);
      csv.row({re, crossflow_reynolds_ratio(re)});
    }
    say("%s", line.c_str());
    say("Mach fade w(Mn), Mn %.1f -> %.1f: Mn 0.40 %.3f, 0.45 %.3f, 0.50 %.3f, 0.55 %.3f, "
        "0.60 %.3f",
        kReynoldsFadeStartMn, kReynoldsFadeEndMn, crossflow_reynolds_weight(0.40),
        crossflow_reynolds_weight(0.45), crossflow_reynolds_weight(0.50),
        crossflow_reynolds_weight(0.55), crossflow_reynolds_weight(0.60));
  }
  // Mach fade against Jorgensen figure 3 (Jones, Cincotta & Walker, ref. 54; readings in
  // REFERENCES 1.8.1): implied w = (1 - Cdn_Jones / Cdn_1) / (1 - r), and the model Cdn with
  // the current fade (Mn 0.4 -> 0.6, MODEL.md 7.2-5) and the first one (0.4 -> 0.5)
  {
    struct Jones {
      double mn, re_n, cdn;
    };
    const Jones pts[] = {{0.25, 1.2e6, 0.27},  {0.25, 3.9e6, 0.61}, {0.25, 1.07e7, 0.54},
                         {0.30, 1.45e6, 0.33}, {0.30, 4.5e6, 0.64}, {0.30, 1.3e7, 0.54},
                         {0.40, 1.85e6, 0.55}, {0.40, 7.3e6, 0.90}, {0.40, 1.6e7, 0.62},
                         {0.45, 2.1e6, 0.76},  {0.50, 2.5e6, 1.18}, {0.50, 7.7e6, 1.03}};
    const double old_end = 0.5;
    Csv csv(dir / "check_crossflow_mn_fade.csv",
            "mn,re_n,cdn_jones,cdn1,r,w_implied,cdn_model_fade_0.4_0.6,cdn_model_fade_0.4_0.5,"
            "w_fade_0.4_0.6,w_fade_0.4_0.5");
    double ss_new = 0, ss_old = 0, max_new = 0, max_old = 0;
    std::string implied = "  implied w = (1 - Cdn_Jones/Cdn_1)/(1 - r):";
    double last_mn = -1;
    for (const auto& p : pts) {
      const double c1 = crossflow_drag_coefficient(p.mn);
      const double r = crossflow_reynolds_ratio(p.re_n);
      const double wi = (1.0 - p.cdn / c1) / (1.0 - r);
      const double c_new = crossflow_drag_coefficient(p.mn, p.re_n);
      const double c_old = crossflow_drag_coefficient(p.mn, p.re_n, kReynoldsFadeStartMn, old_end);
      csv.row({p.mn, p.re_n, p.cdn, c1, r, wi, c_new, c_old, crossflow_reynolds_weight(p.mn),
               crossflow_reynolds_weight(p.mn, kReynoldsFadeStartMn, old_end)});
      ss_new += (c_new - p.cdn) * (c_new - p.cdn);
      ss_old += (c_old - p.cdn) * (c_old - p.cdn);
      max_new = std::max(max_new, std::fabs(c_new - p.cdn));
      max_old = std::max(max_old, std::fabs(c_old - p.cdn));
      char b[64];
      if (p.mn != last_mn)
        std::snprintf(b, sizeof b, "%sMn %.2f: %.2f", last_mn < 0 ? " " : "; ", p.mn, wi);
      else
        std::snprintf(b, sizeof b, ", %.2f", wi);
      implied += b;
      last_mn = p.mn;
    }
    const double n = static_cast<double>(std::size(pts));
    say("Mach fade vs Jorgensen figure 3 (Jones et al., %zu points, Mn 0.25-0.50): model - Jones "
        "Cdn: fade Mn 0.4 -> 0.6 RMS %.3f, max |%.3f|; first fade 0.4 -> 0.5 RMS %.3f, max |%.3f|",
        std::size(pts), std::sqrt(ss_new / n), max_new, std::sqrt(ss_old / n), max_old);
    say("%s", implied.c_str());
  }
  say("");
}

// ------------------------------------- V1 ----------------------------------------------
bool v1(const fs::path& dir) {
  say("== V1: local-cone approximation applied to cones vs REFERENCES 6.A (criterion +-0.004) ==");
  const double sig[] = {5, 7.5, 10, 12.5, 15, 20};
  const double mach[] = {1.5, 2, 3, 5, 10};
  const double ref[5][6] = {{0.040, 0.077, 0.124, 0.178, 0.240, 0.387},
                            {0.034, 0.066, 0.105, 0.150, 0.202, 0.326},
                            {0.028, 0.055, 0.088, 0.127, 0.173, 0.284},
                            {0.023, 0.046, 0.075, 0.111, 0.154, 0.261},
                            {0.019, 0.039, 0.067, 0.102, 0.144, 0.249}};
  const double ref_inf[6] = {0.016, 0.036, 0.063, 0.098, 0.140, 0.245};
  Csv csv(dir / "v1_cone.csv", "sigma_deg,mach,model_ca_nose,ref_6A,diff");
  double worst = 0;
  std::string hdr = "| M | ";
  for (double s : sig) hdr += std::to_string(s).substr(0, 4) + "° | ";
  say("%s", hdr.c_str());
  std::vector<AeroModel> cones;
  for (double s : sig) cones.emplace_back(nose_only(NoseShape::Cone, 0.5 / std::tan(s * kDeg)));
  for (int i = 0; i < 5; ++i) {
    std::string row = "| " + std::to_string(mach[i]).substr(0, 4) + " |";
    for (int j = 0; j < 6; ++j) {
      const double v = cones[j].nose_pressure_ca(mach[i]);
      const double diff = v - ref[i][j];
      worst = std::max(worst, std::fabs(diff));
      csv.row({sig[j], mach[i], v, ref[i][j], diff});
      char b[64];
      std::snprintf(b, sizeof b, " %.4f (%+.4f) |", v, diff);
      row += b;
    }
    say("%s", row.c_str());
  }
  double worst_inf = 0;
  for (int j = 0; j < 6; ++j) {
    const double v = cone_flow(200.0, sig[j] * kDeg, 1.4).cp;
    worst_inf = std::max(worst_inf, std::fabs(v - ref_inf[j]));
    csv.row({sig[j], 200.0, v, ref_inf[j], v - ref_inf[j]});
  }
  say("M = infinity column (solver at M = 200, outside the model range): max |diff| %.4f",
      worst_inf);
  // Interpolation in Mach between table knots (cone 10 deg, ogives of A, B, f = 3)
  double worst_interp = 0, at_m = 0;
  std::string at_shape;
  struct Item {
    std::string name;
    AeroGeometry g;
  };
  std::vector<Item> items = {{"cone 10 deg", nose_only(NoseShape::Cone, 0.5 / std::tan(10 * kDeg))},
                             {"ogive f=3", nose_only(NoseShape::TangentOgive, 3.0)},
                             {"rocket A", rocket_a().geometry()},
                             {"rocket B", rocket_b().geometry()}};
  Csv ci(dir / "v1_interpolation.csv", "shape,mach,table,direct,diff");
  for (const auto& it : items) {
    AeroModel m(it.g);
    for (double mm : {1.525, 1.775, 2.325, 2.975, 3.45, 4.95, 6.125, 8.875, 12.25, 17.75, 24.75}) {
      if (mm < m.derived().local_cone_start_mach) continue;
      const double t = m.nose_pressure_ca(mm), d = m.local_cone_ca(mm);
      ci.row({mm, t, d, t - d}, it.name);
      if (std::fabs(t - d) > worst_interp) {
        worst_interp = std::fabs(t - d);
        at_m = mm;
        at_shape = it.name;
      }
    }
  }
  say("Mach interpolation of the nose table between knots: max |table - direct| %.2e (%s, M %.3f)",
      worst_interp, at_shape.c_str(), at_m);
  const bool ok = worst <= 0.004;
  say("V1 %s: max |diff| %.4f over 30 points (M 1.5-10)", verdict(ok), worst);
  say("");
  return ok;
}

// ------------------------------------- V2 ----------------------------------------------
bool v2(const fs::path& dir) {
  say("== V2: tangent ogive f_N = 3, nose pressure + friction vs Seiff & Sandahl (+-10%%) ==");
  say("Reynolds number (nose length) 4e6 [assumption: TR 1386, same Ames facility], turbulent "
      "friction (model), T = %.2f K", kDefaultStaticTemperatureK);
  AeroModel og(nose_only(NoseShape::TangentOgive, 3.0));
  AeroModel cone(nose_only(NoseShape::Cone, 3.0));
  const double mach[] = {2.75, 3.5, 4.0};
  const double ref_og[] = {0.116, 0.103, 0.097};
  const double ref_cone[] = {0.089, 0.083, 0.080};
  Csv csv(dir / "v2_ogive.csv",
          "shape,mach,re,ca_nose_pressure,ca_friction,ca_total,ref,rel_err");
  bool ok = true;
  say("| M | wave (local cone) | friction | total | Seiff & Sandahl | error | verdict |");
  for (int i = 0; i < 3; ++i) {
    const auto b = og.breakdown(mach[i], 0, 4e6, false);
    const double tot = b.ca0_nose_pressure + b.ca0_friction_body;
    const double err = tot / ref_og[i] - 1.0;
    const bool pass = std::fabs(err) <= 0.10;
    ok = ok && pass;
    csv.row({mach[i], 4e6, b.ca0_nose_pressure, b.ca0_friction_body, tot, ref_og[i], err}, "ogive");
    say("| %.2f | %.4f | %.4f | %.4f | %.3f | %+.1f%% | %s |", mach[i], b.ca0_nose_pressure,
        b.ca0_friction_body, tot, ref_og[i], 100 * err, verdict(pass));
  }
  say("Sensitivity (ogive total): Re 2e6 / 8e6 at M 2.75: %.4f / %.4f; at M 4: %.4f / %.4f",
      og.breakdown(2.75, 0, 2e6, false).ca0 - og.breakdown(2.75, 0, 2e6, false).ca0_base,
      og.breakdown(2.75, 0, 8e6, false).ca0 - og.breakdown(2.75, 0, 8e6, false).ca0_base,
      og.breakdown(4.0, 0, 2e6, false).ca0 - og.breakdown(4.0, 0, 2e6, false).ca0_base,
      og.breakdown(4.0, 0, 8e6, false).ca0 - og.breakdown(4.0, 0, 8e6, false).ca0_base);
  say("Same procedure on the f_N = 3 cone (information; Taylor-Maccoll wave drag is exact here):");
  for (int i = 0; i < 3; ++i) {
    const auto b = cone.breakdown(mach[i], 0, 4e6, false);
    const double tot = b.ca0_nose_pressure + b.ca0_friction_body;
    csv.row({mach[i], 4e6, b.ca0_nose_pressure, b.ca0_friction_body, tot, ref_cone[i],
             tot / ref_cone[i] - 1.0},
            "cone");
    say("  cone M %.2f: wave %.4f + friction %.4f = %.4f vs measured %.3f (%+.1f%%); "
        "measured - wave = %.4f",
        mach[i], b.ca0_nose_pressure, b.ca0_friction_body, tot, ref_cone[i],
        100 * (tot / ref_cone[i] - 1.0), ref_cone[i] - b.ca0_nose_pressure);
  }
  say("V2 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------- V3 ----------------------------------------------
bool v3(const fs::path& dir) {
  say("== V3: Hart body friction, M 0.68-0.88, Re_L 3e7 vs Hart turbulent estimate (+-10%%) ==");
  say("Nose contour from RM L52E06 table I (tabulated); static temperature 288.15 K "
      "(low-altitude free flight) [assumption]");
  AeroModel m(hart_body());
  AeroModel m_og(hart_body_tangent_ogive());
  const auto& d = m.derived();
  say("Hart body: D %.4f m, L %.4f m (l/d %.2f), Ln %.4f m, wetted/S %.2f (tangent-ogive "
      "approximation of the first run: %.2f)",
      hart_body().diameter, hart_body().length, d.length_over_diameter, hart_body().nose_length,
      d.body_wetted_area / d.reference_area,
      m_og.derived().body_wetted_area / m_og.derived().reference_area);
  const double mach[] = {0.68, 0.78, 0.88};
  const double ref[] = {0.098, 0.097, 0.093};
  Csv csv(dir / "v3_hart_friction.csv",
          "mach,re_L,ca_friction,ref,rel_err,ca_friction_tangent_ogive,rel_err_tangent_ogive");
  bool ok = true;
  say("| M | model friction CA | Hart estimate | error | verdict | (tangent-ogive nose: value, error) |");
  for (int i = 0; i < 3; ++i) {
    const auto b = m.breakdown(mach[i], 0, 3e7, false, 288.15);
    const auto bo = m_og.breakdown(mach[i], 0, 3e7, false, 288.15);
    const double err = b.ca0_friction_body / ref[i] - 1.0;
    const double err_og = bo.ca0_friction_body / ref[i] - 1.0;
    const bool pass = std::fabs(err) <= 0.10;
    ok = ok && pass;
    csv.row({mach[i], 3e7, b.ca0_friction_body, ref[i], err, bo.ca0_friction_body, err_og});
    say("| %.2f | %.4f | %.3f | %+.1f%% | %s | %.4f, %+.1f%% |", mach[i], b.ca0_friction_body,
        ref[i], 100 * err, verdict(pass), bo.ca0_friction_body, 100 * err_og);
  }
  say("V3 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------- V4 ----------------------------------------------
bool v4(const fs::path& dir) {
  say("== V4: Hart body nose pressure, M 1.04-1.24 vs measured fore drag - viscous estimate "
      "(+-0.02) ==");
  say("Target = measured fore drag - Hart's own fully turbulent viscous estimate (both read "
      "from figure 12); Hart notes that the low subsonic fore drag indicates laminar flow, i.e. "
      "the viscous estimate is high and the target correspondingly low.");
  AeroModel m(hart_body());
  AeroModel m_og(hart_body_tangent_ogive());
  const auto& d = m.derived();
  say("Nose (table I contour, f_N 3.5): largest surface angle %.2f deg at the tip, M_att %.3f, "
      "local cone from M %.2f, Barrowman 4-43 at M 1: %.4f; tangent ogive f 3.5: tip %.2f deg, "
      "M_att %.3f",
      d.nose_tip_half_angle_rad / kDeg, d.attachment_mach, d.local_cone_start_mach,
      d.nose_ca_mach1, m_og.derived().nose_tip_half_angle_rad / kDeg,
      m_og.derived().attachment_mach);
  struct Pt {
    double mach, fore, visc;
  };
  const Pt pts[] = {{1.04, 0.133, 0.087}, {1.06, 0.142, 0.086}, {1.08, 0.150, 0.083},
                    {1.12, 0.150, 0.083}, {1.16, 0.150, 0.083}, {1.22, 0.147, 0.082},
                    {1.24, 0.147, 0.082}};
  Csv csv(dir / "v4_hart_nose.csv",
          "mach,model_ca_nose,measured_fore,hart_viscous,target,diff,model_tangent_ogive,"
          "diff_tangent_ogive");
  bool ok = true;
  double worst = 0;
  say("| M | model nose pressure | measured fore drag | Hart viscous | target | diff | verdict | "
      "(tangent ogive: value, diff) |");
  for (const auto& p : pts) {
    const double v = m.nose_pressure_ca(p.mach), vo = m_og.nose_pressure_ca(p.mach);
    const double target = p.fore - p.visc;
    const bool pass = std::fabs(v - target) <= 0.02;
    ok = ok && pass;
    worst = std::max(worst, std::fabs(v - target));
    csv.row({p.mach, v, p.fore, p.visc, target, v - target, vo, vo - target});
    say("| %.2f | %.4f | %.3f | %.3f | %.3f | %+.4f | %s | %.4f, %+.4f |", p.mach, v, p.fore,
        p.visc, target, v - target, verdict(pass), vo, vo - target);
  }
  say("Model nose pressure (table I contour) at M 1.0 / 1.3 / 1.4 / 1.5 / 2.0 / 3.0: %.4f / "
      "%.4f / %.4f / %.4f / %.4f / %.4f",
      m.nose_pressure_ca(1.0), m.nose_pressure_ca(1.3), m.nose_pressure_ca(1.4),
      m.nose_pressure_ca(1.5), m.nose_pressure_ca(2.0), m.nose_pressure_ca(3.0));
  say("V4 %s: not contradicted by Hart's data (largest |diff| %.4f of the 0.02 allowed); "
      "this does not confirm the shape of the transonic bridge.",
      verdict(ok), worst);
  say("");
  return ok;
}

// ------------------------------------- V5 ----------------------------------------------
constexpr int kWindowHalf = 50;  // +-50 steps: the "interval" of the average slope
constexpr double kRatioLimit = 20.0;

struct SweepStat {
  double ratio = 0;  // largest |delta| / mean |delta| over the window
  double at_mach = 0, at_alpha_deg = 0;
  long flagged = 0;
  double max_delta = 0;
};

void merge(SweepStat& into, const SweepStat& s) {
  into.flagged += s.flagged;
  into.max_delta = std::max(into.max_delta, s.max_delta);
  if (s.ratio > into.ratio) {
    into.ratio = s.ratio;
    into.at_mach = s.at_mach;
    into.at_alpha_deg = s.at_alpha_deg;
  }
}

// f: samples of one sweep; loc(i) gives (mach, alpha_deg) of the step i -> i+1.
void scan(const std::vector<double>& f, const std::function<std::pair<double, double>(std::size_t)>& loc,
          SweepStat& st) {
  const std::size_t n = f.size() - 1;
  std::vector<double> delta(n), prefix(n + 1, 0.0);
  double fmax = 0;
  for (double v : f) fmax = std::max(fmax, std::fabs(v));
  for (std::size_t i = 0; i < n; ++i) {
    delta[i] = std::fabs(f[i + 1] - f[i]);
    prefix[i + 1] = prefix[i] + delta[i];
    st.max_delta = std::max(st.max_delta, delta[i]);
  }
  const double noise_floor = 1e-10 * fmax;  // ignore round-off level differences
  for (std::size_t i = 0; i < n; ++i) {
    if (!(delta[i] > noise_floor)) continue;
    const std::size_t lo = i >= static_cast<std::size_t>(kWindowHalf) ? i - kWindowHalf : 0;
    const std::size_t hi = std::min(n - 1, i + kWindowHalf);
    const double mean = (prefix[hi + 1] - prefix[lo]) / static_cast<double>(hi - lo + 1);
    const double ratio = delta[i] / mean;
    if (ratio > kRatioLimit) ++st.flagged;
    if (ratio > st.ratio) {
      st.ratio = ratio;
      const auto [m, a] = loc(i);
      st.at_mach = m;
      st.at_alpha_deg = a;
    }
  }
}

struct V5Shape {
  std::string name;
  AeroGeometry g;
  bool engine_on;
};

// Steepest x_cp change along Mach, |x_cp(M + dM) - x_cp(M)| / dM / D on the V5 grid
// (M 0-25 step 0.001, alpha 0-15 deg step 0.01 deg, Re_L 1e8, engine off). The window test
// cannot see a steep but continuous change; this reports it (review finding I1).
struct SlopeStat {
  double slope = 0;  // D per unit Mach
  double at_mach = 0, at_alpha_deg = 0;  // middle of the step, alpha of the sweep
};

SlopeStat max_xcp_mach_slope(const AeroModel& model) {
  const long nm = 25000, na = 1500;
  const double dm = 0.001, D = model.geometry().diameter;
  const unsigned nthreads = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
  std::vector<SlopeStat> part(nthreads);
  std::vector<std::thread> pool;
  for (unsigned t = 0; t < nthreads; ++t) {
    pool.emplace_back([&, t] {
      const long begin = (na + 1) * t / nthreads, end = (na + 1) * (t + 1) / nthreads;
      for (long j = begin; j < end; ++j) {
        const double a = static_cast<double>(j) * 0.01;
        double prev = model.evaluate(0.0, a * kDeg, 1e8, false).xcp_m;
        for (long i = 1; i <= nm; ++i) {
          const double x = model.evaluate(static_cast<double>(i) * dm, a * kDeg, 1e8, false).xcp_m;
          const double s = std::fabs(x - prev) / dm / D;
          if (s > part[t].slope) part[t] = {s, (static_cast<double>(i) - 0.5) * dm, a};
          prev = x;
        }
      }
    });
  }
  for (auto& th : pool) th.join();
  SlopeStat best;
  for (const auto& p : part)
    if (p.slope > best.slope) best = p;
  return best;
}

void v5_xcp_mach_slope(const fs::path& dir) {
  say("x_cp change along Mach (not judged; the window test cannot see steep continuous changes). "
      "Fade of the crossflow Reynolds effect: current Mn %.1f -> %.1f, first 0.4 -> 0.5; "
      "'figure 1 only' = AeroOptions{false}. Re_L 1e8, engine off.",
      kReynoldsFadeStartMn, kReynoldsFadeEndMn);
  struct Variant {
    const char* name;
    AeroOptions opt;
  };
  const Variant variants[] = {{"fade 0.4-0.6", AeroOptions{}},
                              {"fade 0.4-0.5", AeroOptions{true, kReynoldsFadeStartMn, 0.5}},
                              {"figure 1 only", AeroOptions{false}}};
  struct Item {
    const char* name;
    AeroGeometry g;
  };
  const Item items[] = {{"A", rocket_a().geometry()}, {"B", rocket_b().geometry()}};
  Csv grid(dir / "v5_xcp_mach_slope.csv",
           "shape,model,max_slope_D_per_mach,at_mach,at_alpha_deg");
  Csv span(dir / "v5_fade_span.csv",
           "shape,model,alpha_deg,mach_start,mach_end,xcp_start_m,xcp_end_m,travel_D,"
           "peak_slope_D_per_mach,peak_at_mach");
  say("  Largest |dx_cp/dM| on the V5 grid [D per Mach]:");
  say("  | shape | fade 0.4-0.6 | fade 0.4-0.5 | figure 1 only |");
  say("  |---|---|---|---|");
  for (const auto& it : items) {
    std::string row = std::string("  | ") + it.name + " |";
    for (const auto& v : variants) {
      const AeroModel model(it.g, v.opt);
      const SlopeStat s = max_xcp_mach_slope(model);
      grid.row({s.slope, s.at_mach, s.at_alpha_deg}, std::string(it.name) + "," + v.name);
      char b[96];
      std::snprintf(b, sizeof b, " %.2f (M %.4f, α %.2f°) |", s.slope, s.at_mach, s.at_alpha_deg);
      row += b;
    }
    say("%s", row.c_str());
  }
  // Mach span of the fade at fixed alpha (Mn = start/end over sin alpha): x_cp at both ends
  // and the steepest step inside (dM = 0.001). 'figure 1 only' over the current span.
  say("  Fade span at fixed alpha: x_cp at the start and end of the span, travel and steepest "
      "|dx_cp/dM| inside (dM 0.001):");
  say("  | shape | model | α [deg] | M span | x_cp start -> end [m] | travel [D] | peak "
      "[D/Mach] at M |");
  say("  |---|---|---|---|---|---|---|");
  for (const auto& it : items) {
    const double D = it.g.diameter;
    for (const auto& v : variants) {
      const AeroModel model(it.g, v.opt);
      const double end_mn = v.opt.crossflow_reynolds_effect ? v.opt.reynolds_fade_end_mn
                                                            : kReynoldsFadeEndMn;
      for (double ad : {2.0, 5.0, 10.0, 15.0}) {
        const double sa = std::sin(ad * kDeg);
        const double m0 = kReynoldsFadeStartMn / sa, m1 = end_mn / sa;
        const long n = std::max(1L, std::lround((m1 - m0) / 0.001));
        const double dm = (m1 - m0) / static_cast<double>(n);
        const double x0 = model.evaluate(m0, ad * kDeg, 1e8, false).xcp_m;
        double prev = x0, peak = 0, peak_m = m0;
        for (long i = 1; i <= n; ++i) {
          const double m = m0 + static_cast<double>(i) * dm;
          const double x = model.evaluate(m, ad * kDeg, 1e8, false).xcp_m;
          const double s = std::fabs(x - prev) / dm / D;
          if (s > peak) {
            peak = s;
            peak_m = m - 0.5 * dm;
          }
          prev = x;
        }
        span.row({ad, m0, m1, x0, prev, (prev - x0) / D, peak, peak_m},
                 std::string(it.name) + "," + v.name);
        say("  | %s | %s | %g | %.3f-%.3f | %.3f -> %.3f | %+.2f | %.2f at %.3f |", it.name,
            v.name, ad, m0, m1, x0, prev, (prev - x0) / D, peak, peak_m);
      }
    }
  }
}

bool v5(const fs::path& dir) {
  say("== V5: continuity, M 0-25 step 0.001, alpha 0-15 deg step 0.01 deg (Re_L 1e8) ==");
  say("Criterion: no neighbour difference larger than %.0f x the mean |difference| over a "
      "window of +-%d steps around it (differences below 1e-10 x max|f| of the sweep ignored)",
      kRatioLimit, kWindowHalf);
  const int nm = 25000, na = 1500;
  auto mach_of = [](long i) { return static_cast<double>(i) * 0.001; };
  auto alpha_of = [](long j) { return static_cast<double>(j) * 0.01; };
  AeroGeometry fin = rocket_a().geometry();
  fin.fins = FinGeometry::defaults(fin.diameter);
  std::vector<V5Shape> shapes = {{"A", rocket_a().geometry(), false},
                                 {"A engine on", rocket_a().geometry(), true},
                                 {"B", rocket_b().geometry(), false},
                                 {"A + default fins", fin, false}};
  Csv csv(dir / "v5_continuity.csv",
          "shape,quantity,sweep,max_ratio,at_mach,at_alpha_deg,points_over_20,max_neighbour_diff");
  bool ok = true;
  const unsigned nthreads = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
  const char* qname[3] = {"CA", "CN", "x_cp"};
  for (const auto& sh : shapes) {
    const AeroModel model(sh.g);
    std::array<std::array<SweepStat, 2>, 3> total{};  // [quantity][direction]
    // direction 0: Mach sweeps at each alpha; direction 1: alpha sweeps at each Mach
    for (int dirn = 0; dirn < 2; ++dirn) {
      const long nsweeps = dirn == 0 ? na + 1 : nm + 1;
      std::vector<std::array<SweepStat, 3>> part(nthreads);
      std::vector<std::thread> pool;
      for (unsigned t = 0; t < nthreads; ++t) {
        pool.emplace_back([&, t] {
          const long begin = nsweeps * t / nthreads, end = nsweeps * (t + 1) / nthreads;
          const long len = dirn == 0 ? nm + 1 : na + 1;
          std::vector<double> ca(len), cn(len), xcp(len);
          for (long k = begin; k < end; ++k) {
            for (long i = 0; i < len; ++i) {
              const double m = dirn == 0 ? mach_of(i) : mach_of(k);
              const double a = dirn == 0 ? alpha_of(k) : alpha_of(i);
              const AeroCoefficients c = model.evaluate(m, a * kDeg, 1e8, sh.engine_on);
              ca[i] = c.ca;
              cn[i] = c.cn;
              xcp[i] = c.xcp_m;
            }
            auto loc = [&](std::size_t i) {
              return dirn == 0 ? std::make_pair(mach_of(static_cast<long>(i)), alpha_of(k))
                               : std::make_pair(mach_of(k), alpha_of(static_cast<long>(i)));
            };
            scan(ca, loc, part[t][0]);
            scan(cn, loc, part[t][1]);
            scan(xcp, loc, part[t][2]);
          }
        });
      }
      for (auto& th : pool) th.join();
      for (unsigned t = 0; t < nthreads; ++t)
        for (int q = 0; q < 3; ++q) merge(total[q][dirn], part[t][q]);
    }
    for (int q = 0; q < 3; ++q) {
      for (int dirn = 0; dirn < 2; ++dirn) {
        const SweepStat& s = total[q][dirn];
        ok = ok && s.flagged == 0;
        csv.row({s.ratio, s.at_mach, s.at_alpha_deg, static_cast<double>(s.flagged), s.max_delta},
                sh.name + "," + qname[q] + "," + (dirn == 0 ? "mach" : "alpha"));
        say("  %-17s %-4s %s-sweep: max ratio %6.2f at M %.3f, alpha %.2f deg; points over 20: %ld",
            sh.name.c_str(), qname[q], dirn == 0 ? "Mach " : "alpha", s.ratio, s.at_mach,
            s.at_alpha_deg, s.flagged);
      }
    }
    // Explicit seams: value on both sides of every switching Mach number
    std::vector<double> seams = {0.68, 0.8, 0.9, 1.0, 1.04, 1.06, 1.2, 1.4,
                                 model.derived().local_cone_start_mach, 8.0, 25.0};
    // A step would not shrink with the offset; a continuous function changes by slope x 2 eps.
    double worst = 0, worst10 = 0;
    for (double eps : {1e-9, 1e-10})
      for (double s : seams)
        for (double a : {0.0, 2.0, 5.0, 10.0, 15.0}) {
          const auto lo = model.evaluate(s - eps, a * kDeg, 1e8, sh.engine_on);
          const auto hi = model.evaluate(s + eps, a * kDeg, 1e8, sh.engine_on);
          double& w = eps > 5e-10 ? worst : worst10;
          w = std::max({w, std::fabs(hi.ca - lo.ca), std::fabs(hi.cn - lo.cn),
                        std::fabs(hi.xcp_m - lo.xcp_m) / sh.g.diameter});
        }
    say("  %-17s seams (M +- eps at the switching points): max change %.2e (eps 1e-9), %.2e "
        "(eps 1e-10) (CA, CN; x_cp in D)",
        sh.name.c_str(), worst, worst10);
    // Crossflow Reynolds effect (MODEL.md 7.2), alpha direction: the angles where Mn crosses
    // the fade limits 0.4 / 0.5 and where Re_n crosses each figure-2 knot (Re_L 1e8)
    double worst_a = 0, worst_a10 = 0;
    int n_a = 0;
    const double dl = sh.g.diameter / sh.g.length;
    auto jump_at = [&](double m, double a_rad) {
      if (!(a_rad > 1e-6 && a_rad < 15.0 * kDeg)) return;
      for (double eps : {1e-9, 1e-10}) {
        const auto lo = model.evaluate(m, a_rad - eps, 1e8, sh.engine_on);
        const auto hi = model.evaluate(m, a_rad + eps, 1e8, sh.engine_on);
        double& w = eps > 5e-10 ? worst_a : worst_a10;
        w = std::max({w, std::fabs(hi.ca - lo.ca), std::fabs(hi.cn - lo.cn),
                      std::fabs(hi.xcp_m - lo.xcp_m) / sh.g.diameter});
      }
      ++n_a;
    };
    for (double m : {1.0, 2.0, 2.5, 3.0, 4.0, 5.0, 7.0, 10.0, 25.0})
      for (double mn : {kReynoldsFadeStartMn, kReynoldsFadeEndMn})
        jump_at(m, std::asin(std::min(1.0, mn / m)));
    for (double re_n : {1.0e5, 1.6e5, 2.0e5, 2.5e5, 3.0e5, 3.25e5, 3.5e5, 3.78e5, 3.96e5, 4.11e5,
                        4.25e5, 4.36e5, 4.6e5, 5.0e5, 6.0e5, 7.0e5, 8.0e5, 1.0e6, 1.2e6, 1.5e6})
      for (double m : {0.3, 1.0, 3.0}) jump_at(m, std::asin(std::min(1.0, re_n / (1e8 * dl))));
    say("  %-17s seams (alpha +- eps rad at Mn = %.1f/%.1f and at the figure-2 knots, %d points): "
        "max change %.2e (eps 1e-9), %.2e (eps 1e-10)",
        sh.name.c_str(), kReynoldsFadeStartMn, kReynoldsFadeEndMn, n_a, worst_a, worst_a10);
  }
  v5_xcp_mach_slope(dir);
  say("V5 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------- V6 ----------------------------------------------
bool v6(const fs::path& dir) {
  say("== V6: cost per evaluate() after construction (criterion <= 10 us) ==");
#ifdef NDEBUG
  say("Build: optimised (NDEBUG defined)");
#else
  say("Build: NDEBUG not defined - timings are not from a Release build");
#endif
  AeroGeometry fin = rocket_a().geometry();
  fin.fins = FinGeometry::defaults(fin.diameter);
  struct Item {
    std::string name;
    AeroGeometry g;
  };
  std::vector<Item> items = {{"A", rocket_a().geometry()},
                             {"B", rocket_b().geometry()},
                             {"A + default fins", fin}};
  const int n = 2000000;
  std::mt19937_64 rng(20261208);
  std::uniform_real_distribution<double> um(0.0, 25.0), ua(0.0, 15.0 * kDeg), ulr(6.0, 9.0);
  std::vector<double> m(n), a(n), re(n);
  std::vector<char> on(n);
  for (int i = 0; i < n; ++i) {
    m[i] = um(rng);
    a[i] = ua(rng);
    re[i] = std::pow(10.0, ulr(rng));
    on[i] = static_cast<char>(rng() & 1u);
  }
  Csv csv(dir / "v6_timing.csv", "shape,evaluations,construct_s,ns_per_evaluate");
  bool ok = true;
  for (const auto& it : items) {
    const auto t0 = std::chrono::steady_clock::now();
    const AeroModel model(it.g);
    const auto t1 = std::chrono::steady_clock::now();
    double sink = 0;
    for (int i = 0; i < n; ++i) {
      const AeroCoefficients c = model.evaluate(m[i], a[i], re[i], on[i] != 0);
      sink += c.ca + c.cn + c.xcp_m;
    }
    const auto t2 = std::chrono::steady_clock::now();
    const double ns = std::chrono::duration<double, std::nano>(t2 - t1).count() / n;
    const double cs = std::chrono::duration<double>(t1 - t0).count();
    ok = ok && ns <= 10000.0;
    csv.row({static_cast<double>(n), cs, ns}, it.name);
    say("  %-17s %d random (M 0-25, alpha 0-15 deg, Re 1e6-1e9, engine on/off): %.0f ns per call "
        "(construction %.3f s; checksum %.6e)",
        it.name.c_str(), n, ns, cs, sink);
  }
  say("V6 %s", verdict(ok));
  say("");
  return ok;
}

// ------------------------------------- V7 ----------------------------------------------
void v7_rocket(const fs::path& dir, const Rocket& r) {
  const AeroGeometry g = r.geometry();
  const AeroModel model(g);
  const auto& d = model.derived();
  const double D = r.diameter;
  const double fair_ogive = ogive_volume_centroid(D, g.nose_length) / g.nose_length;
  const MassPoint lift = centre_of_gravity(r, false, fair_ogive);
  const MassPoint burn = centre_of_gravity(r, true, fair_ogive);
  say("Rocket %s: D %.2f m, L %.2f m (l/d %.2f), tangent-ogive nose Ln %.2f m (f_N %.3f, tip "
      "half-angle %.2f deg), S %.4f m2",
      r.name, D, g.length, d.length_over_diameter, g.nose_length, g.nose_length / D,
      d.nose_tip_half_angle_rad / kDeg, d.reference_area);
  say("  A_e (stage 1) = %.4f m2 = %.3f S; wetted area %.2f m2 (%.2f S); planform %.3f m2, "
      "centroid %.3f m; x_pot %.3f m",
      g.nozzle_exit_area, g.nozzle_exit_area / d.reference_area, d.body_wetted_area,
      d.body_wetted_area / d.reference_area, d.body_planform_area, d.body_planform_centroid,
      d.x_potential);
  say("  eta(Mn=0) = %.4f (figure 4, l/d %.2f); M_att %.3f; local cone from M %.2f; nose CA at "
      "M 1 (4-43) %.4f",
      d.eta_low_mach, d.length_over_diameter, d.attachment_mach, d.local_cone_start_mach,
      d.nose_ca_mach1);
  say("  Mass: lift-off %.0f kg, x_cg %.3f m; stage-1 burnout %.0f kg, x_cg %.3f m "
      "(fairing+payload CG at %.3f Ln = ogive-volume centroid)",
      lift.mass, lift.x_cg, burn.mass, burn.x_cg, fair_ogive);
  const MassPoint lift_cone = centre_of_gravity(r, false, 0.75);
  const MassPoint lift_cyl = centre_of_gravity(r, false, 0.5);
  say("  Fairing-mass assumption sensitivity (lift-off x_cg): uniform cone %.3f m, uniform "
      "cylinder %.3f m (vs ogive %.3f m; static margin shift %+.3f / %+.3f D)",
      lift_cone.x_cg, lift_cyl.x_cg, lift.x_cg, -(lift_cone.x_cg - lift.x_cg) / D,
      -(lift_cyl.x_cg - lift.x_cg) / D);
  {
    Csv cg(dir / (std::string("v7_") + r.name + "_mass.csv"),
           "state,mass_kg,x_cg_m,fairing_cg_fraction");
    cg.row({lift.mass, lift.x_cg, fair_ogive}, "liftoff");
    cg.row({burn.mass, burn.x_cg, fair_ogive}, "stage1_burnout");
    cg.row({lift_cone.mass, lift_cone.x_cg, 0.75}, "liftoff_fairing_cone");
    cg.row({lift_cyl.mass, lift_cyl.x_cg, 0.5}, "liftoff_fairing_cylinder");
  }

  const AeroModel fig1(g, AeroOptions{false});  // Cdn from figure 1 only (before MODEL.md 7.2)
  const double mach_list[] = {0, 0.5, 0.8, 0.9, 0.95, 1.0, 1.05, 1.1, 1.2, 1.5, 2, 3, 5, 10, 25};
  const double re = 1e8;
  auto sm = [&](double xcp, const MassPoint& mp) { return (xcp - mp.x_cg) / D; };
  Csv csv(dir / (std::string("v7_") + r.name + ".csv"),
          "mach,ca0_off_re1e7,ca0_on_re1e7,ca0_off_re1e8,ca0_on_re1e8,ca0_off_re1e9,ca0_on_re1e9,"
          "friction_re1e8,base_off,base_on,nose_pressure,cna_per_rad,cn_5deg,xcp_alpha0_m,"
          "xcp_2deg_m,xcp_5deg_m,sm_liftoff_alpha0,sm_burnout_alpha0,sm_liftoff_2deg,"
          "sm_burnout_2deg,sm_liftoff_5deg,sm_burnout_5deg,re_n_2deg,cdn_2deg,re_n_5deg,cdn_5deg,"
          "cn_5deg_fig1,xcp_2deg_m_fig1,xcp_5deg_m_fig1,sm_liftoff_2deg_fig1,sm_burnout_2deg_fig1");
  struct Row {
    double M, ca0_off, ca0_on, fric, base_off, nose, cna, cn5, x0, x2, x5, re2, cdn2, cn5_f1, x2_f1;
  };
  std::vector<Row> rows;
  for (double M : mach_list) {
    std::vector<double> v = {M};
    for (double rr : {1e7, 1e8, 1e9}) {
      v.push_back(model.breakdown(M, 0, rr, false).ca0);
      v.push_back(model.breakdown(M, 0, rr, true).ca0);
    }
    const auto off = model.breakdown(M, 0, re, false);
    const auto on = model.breakdown(M, 0, re, true);
    const double cna = model.evaluate(M, 1e-6, re, false).cn / 1e-6;
    const auto a2 = model.breakdown(M, 2 * kDeg, re, false);
    const auto a5 = model.breakdown(M, 5 * kDeg, re, false);
    const auto f2 = fig1.evaluate(M, 2 * kDeg, re, false);
    const auto f5 = fig1.evaluate(M, 5 * kDeg, re, false);
    v.insert(v.end(), {off.ca0_friction_body, off.ca0_base, on.ca0_base, off.ca0_nose_pressure, cna,
                       a5.cn, off.xcp, a2.xcp, a5.xcp, sm(off.xcp, lift), sm(off.xcp, burn),
                       sm(a2.xcp, lift), sm(a2.xcp, burn), sm(a5.xcp, lift), sm(a5.xcp, burn),
                       a2.crossflow_reynolds, a2.cdn, a5.crossflow_reynolds, a5.cdn, f5.cn,
                       f2.xcp_m, f5.xcp_m, sm(f2.xcp_m, lift), sm(f2.xcp_m, burn)});
    csv.row(v);
    rows.push_back({M, off.ca0, on.ca0, off.ca0_friction_body, off.ca0_base, off.ca0_nose_pressure,
                    cna, a5.cn, off.xcp, a2.xcp, a5.xcp, a2.crossflow_reynolds, a2.cdn, f5.cn,
                    f2.xcp_m});
  }
  say("  Axial force at alpha 0 (Re_L 1e8):");
  say("  | M | CA0 off | CA0 on | friction | base off | nose pressure |");
  say("  |---|---|---|---|---|---|");
  for (const auto& w : rows)
    say("  | %g | %.4f | %.4f | %.4f | %.4f | %.4f |", w.M, w.ca0_off, w.ca0_on, w.fric, w.base_off,
        w.nose);
  say("  Normal force, centre of pressure and static margin SM = (x_cp - x_cg)/D (Re_L 1e8, Cdn "
      "with the crossflow Reynolds effect). alpha->0 = conventional margin (potential term "
      "only); 2 deg includes the viscous crossflow term:");
  say("  | M | CNa [1/rad] | CN(5°) | x_cp(α→0) [m] | x_cp(2°) [m] | SM α→0 lift-off | SM α→0 "
      "burnout | SM 2° lift-off | SM 2° burnout |");
  say("  |---|---|---|---|---|---|---|---|---|");
  for (const auto& w : rows)
    say("  | %g | %.3f | %.4f | %.3f | %.3f | %.2f | %.2f | %.2f | %.2f |", w.M, w.cna, w.cn5, w.x0,
        w.x2, sm(w.x0, lift), sm(w.x0, burn), sm(w.x2, lift), sm(w.x2, burn));
  say("  Crossflow Reynolds effect at Re_L 1e8 (before = figure 1 only -> after):");
  say("  | M | Re_n(2°) | Cdn(2°) before -> after | CN(5°) | x_cp(2°) [m] | SM 2° lift-off | SM 2° "
      "burnout |");
  say("  |---|---|---|---|---|---|---|");
  for (const auto& w : rows) {
    const double cdn_before = fig1.breakdown(w.M, 2 * kDeg, re, false).cdn;
    say("  | %g | %.3g | %.3f -> %.3f | %.4f -> %.4f | %.3f -> %.3f | %.2f -> %.2f | %.2f -> %.2f |",
        w.M, w.re2, cdn_before, w.cdn2, w.cn5_f1, w.cn5, w.x2_f1, w.x2, sm(w.x2_f1, lift),
        sm(w.x2, lift), sm(w.x2_f1, burn), sm(w.x2, burn));
  }
  say("  CA0 (engine off / on) at Re_L 1e7 | 1e8 | 1e9:");
  say("  | M | 1e7 off | 1e7 on | 1e8 off | 1e8 on | 1e9 off | 1e9 on |");
  say("  |---|---|---|---|---|---|---|");
  for (double M : mach_list) {
    say("  | %g | %.4f | %.4f | %.4f | %.4f | %.4f | %.4f |", M,
        model.breakdown(M, 0, 1e7, false).ca0, model.breakdown(M, 0, 1e7, true).ca0,
        model.breakdown(M, 0, 1e8, false).ca0, model.breakdown(M, 0, 1e8, true).ca0,
        model.breakdown(M, 0, 1e9, false).ca0, model.breakdown(M, 0, 1e9, true).ca0);
  }
  // Lift-off case: sea level (US 1976), M 0.3, Re_L from the atmosphere
  {
    const double t0 = 288.15, rho0 = 1.2250;
    const double v = 0.3 * std::sqrt(1.4 * 287.05 * t0);
    const double re0 = reynolds_number(rho0, v, g.length, t0);
    say("  Lift-off case (sea level, M 0.3, Re_L %.3g, lift-off mass): before -> after", re0);
    say("  | alpha [deg] | Re_n | Cdn before -> after | CN before -> after | x_cp [m] before -> "
        "after | SM lift-off [D] before -> after |");
    say("  |---|---|---|---|---|---|");
    Csv lc(dir / (std::string("v7_") + r.name + "_liftoff.csv"),
           "alpha_deg,re_L,re_n,cdn_fig1,cdn,cn_fig1,cn,xcp_m_fig1,xcp_m,sm_liftoff_fig1,sm_liftoff");
    for (double ad : {0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 7.5, 10.0, 15.0}) {
      const auto b = model.breakdown(0.3, ad * kDeg, re0, false, t0);
      const auto bf = fig1.breakdown(0.3, ad * kDeg, re0, false, t0);
      lc.row({ad, re0, b.crossflow_reynolds, bf.cdn, b.cdn, bf.cn, b.cn, bf.xcp, b.xcp,
              sm(bf.xcp, lift), sm(b.xcp, lift)});
      say("  | %g | %.3g | %.3f -> %.3f | %.4f -> %.4f | %.3f -> %.3f | %.2f -> %.2f |", ad,
          b.crossflow_reynolds, bf.cdn, b.cdn, bf.cn, b.cn, bf.xcp, b.xcp, sm(bf.xcp, lift),
          sm(b.xcp, lift));
    }
  }
  // Dense curves for plotting
  Csv curves(dir / (std::string("v7_") + r.name + "_curves.csv"),
             "mach,ca0_off,ca0_on,friction,base_off,nose_pressure,cn_2deg,cn_5deg,cn_10deg,"
             "cn_15deg,xcp_alpha0_m,xcp_2deg_m,xcp_5deg_m,xcp_15deg_m,sm_liftoff_alpha0,"
             "sm_liftoff_2deg,sm_burnout_2deg,cn_5deg_fig1,xcp_2deg_m_fig1");
  for (int i = 0; i <= 500; ++i) {
    const double M = i * 0.05;
    const auto off = model.breakdown(M, 0, re, false);
    const auto on = model.breakdown(M, 0, re, true);
    const auto a2 = model.evaluate(M, 2 * kDeg, re, false);
    const auto a5 = model.evaluate(M, 5 * kDeg, re, false);
    const auto a10 = model.evaluate(M, 10 * kDeg, re, false);
    const auto a15 = model.evaluate(M, 15 * kDeg, re, false);
    curves.row({M, off.ca0, on.ca0, off.ca0_friction_body, off.ca0_base, off.ca0_nose_pressure,
                a2.cn, a5.cn, a10.cn, a15.cn, off.xcp, a2.xcp_m, a5.xcp_m, a15.xcp_m,
                sm(off.xcp, lift), sm(a2.xcp_m, lift), sm(a2.xcp_m, burn),
                fig1.evaluate(M, 5 * kDeg, re, false).cn, fig1.evaluate(M, 2 * kDeg, re, false).xcp_m});
  }
}

void v7(const fs::path& dir) {
  say("== V7: example rockets A and B (report only) ==");
  // Reynolds number choice: illustrative ascent points with US Standard Atmosphere 1976
  // density and temperature (not a trajectory; D4 computes the real one).
  struct Atm {
    double h_km, rho, t, mach;
  };
  const Atm pts[] = {{0, 1.2250, 288.15, 0.3},     {5, 0.73612, 255.65, 0.8},
                     {10, 0.41351, 223.25, 1.2},   {20, 0.088035, 216.65, 3.0},
                     {30, 0.018012, 226.51, 5.0},  {40, 0.0039957, 250.35, 7.0},
                     {50, 0.0010269, 270.65, 10.0}};
  say("Re_L at illustrative ascent points (US 1976 atmosphere, Sutherland viscosity):");
  say("| h [km] | M | Re_L A (17.8 m) | Re_L B (40.5 m) |");
  say("|---|---|---|---|");
  for (const auto& p : pts) {
    const double v = p.mach * std::sqrt(1.4 * 287.05 * p.t);
    say("| %g | %g | %.2e | %.2e |", p.h_km, p.mach, reynolds_number(p.rho, v, 17.8, p.t),
        reynolds_number(p.rho, v, 40.5, p.t));
  }
  say("Summary tables use Re_L = 1e8 (A in the dense, transonic part of the ascent); CA0 is "
      "also given at 1e7 and 1e9. CN and x_cp depend on Re_L only through the crossflow "
      "Reynolds number Re_n = Re_L (D/L) sin(alpha) (MODEL.md 7.2).");
  say("Upper stages alone (not tabulated): A_e = 0.8 S = %.3f m2 (A), %.3f m2 (B) [assumption]",
      nozzle_exit_area_vacuum_stage(1.4), nozzle_exit_area_vacuum_stage(3.0));
  say("");
  v7_rocket(dir, rocket_a());
  say("");
  v7_rocket(dir, rocket_b());
  say("V7 reported (decision by the user)");
  say("");
}

// ------------------------------------- V8 ----------------------------------------------
bool v8(const fs::path& dir) {
  say("== V8: table input - export rocket A, read back, compare at grid points ==");
  const AeroModel model(rocket_a().geometry());
  std::vector<double> mach, alpha;
  for (int k = 0; k <= 40; ++k) mach.push_back(0.05 * k);
  for (int k = 1; k <= 12; ++k) mach.push_back(2.0 + 0.25 * k);
  for (int k = 6; k <= 25; ++k) mach.push_back(k);
  for (int k = 0; k <= 15; ++k) alpha.push_back(k);
  const fs::path path = dir / "v8_table_A.csv";
  {
    std::ofstream out(path);
    write_table_csv(out, model, mach, alpha, 1e8, false);
  }
  const AeroTable t = AeroTable::read_csv_file(path.string());
  double worst = 0, worst_eval = 0, worst_mid = 0;
  for (std::size_t i = 0; i < mach.size(); ++i)
    for (std::size_t j = 0; j < alpha.size(); ++j) {
      const auto ref = model.evaluate(mach[i], alpha[j] * kDeg, 1e8, false);
      const auto a = t.at(i, j);
      const auto b = t.evaluate(mach[i], alpha[j] * kDeg);
      worst = std::max({worst, std::fabs(a.ca - ref.ca), std::fabs(a.cn - ref.cn),
                        std::fabs(a.xcp_m - ref.xcp_m)});
      worst_eval = std::max({worst_eval, std::fabs(b.ca - ref.ca), std::fabs(b.cn - ref.cn),
                             std::fabs(b.xcp_m - ref.xcp_m)});
      if (i + 1 < mach.size() && j + 1 < alpha.size()) {
        const double mm = 0.5 * (mach[i] + mach[i + 1]), am = 0.5 * (alpha[j] + alpha[j + 1]);
        const auto r2 = model.evaluate(mm, am * kDeg, 1e8, false);
        const auto b2 = t.evaluate(mm, am * kDeg);
        worst_mid = std::max({worst_mid, std::fabs(b2.ca - r2.ca), std::fabs(b2.cn - r2.cn)});
      }
    }
  say("Grid %zu Mach x %zu alpha = %zu rows; stored values read back vs model: max |diff| %.3e "
      "(must be exactly 0)",
      mach.size(), alpha.size(), mach.size() * alpha.size(), worst);
  say("AeroTable::evaluate at the grid points vs model: max |diff| %.3e (limit 1e-12: only the "
      "degree -> radian -> degree round-off of the grid angle)",
      worst_eval);
  say("Information: bilinear interpolation error at cell centres (CA, CN) up to %.4f", worst_mid);

  // Malformed tables must be rejected with a line number
  std::vector<std::string> lines;
  {
    std::ifstream in(path);
    std::string l;
    while (std::getline(in, l)) lines.push_back(l);
  }
  auto join = [](const std::vector<std::string>& v) {
    std::string s;
    for (const auto& l : v) s += l + "\n";
    return s;
  };
  struct Bad {
    std::string what;
    std::vector<std::string> lines;
    int expected_line;
  };
  std::vector<Bad> bad;
  {
    auto v = lines;
    v[0] = "mach,alpha,ca,cn,xcp";
    bad.push_back({"wrong header", v, 1});
  }
  {
    auto v = lines;
    v.erase(v.begin() + 1 + 16 * 3 + 5);  // drop Mach 0.15, alpha 5 deg
    bad.push_back({"missing cell", v, 2 + 16 * 3 + 5});
  }
  {
    auto v = lines;
    std::swap(v[1 + 16 * 2 + 3], v[1 + 16 * 2 + 4]);  // alpha 3 and 4 swapped
    bad.push_back({"unsorted alpha", v, 2 + 16 * 2 + 3});
  }
  {
    auto v = lines;
    std::vector<std::string> blk(v.begin() + 1 + 16 * 4, v.begin() + 1 + 16 * 5);
    v.erase(v.begin() + 1 + 16 * 4, v.begin() + 1 + 16 * 5);
    v.insert(v.begin() + 1 + 16 * 6, blk.begin(), blk.end());  // Mach block out of order
    bad.push_back({"Mach not ascending", v, 2 + 16 * 6});
  }
  {
    auto v = lines;
    v[10] = "0,9,abc,0.1,2.0";
    bad.push_back({"non-numeric value", v, 11});
  }
  {
    auto v = lines;
    v[7] = "0,6,0.25,0.1";
    bad.push_back({"missing column", v, 8});
  }
  bool rejects_ok = true;
  for (const auto& b : bad) {
    std::istringstream in(join(b.lines));
    try {
      (void)AeroTable::read_csv(in);
      say("  %-20s NOT rejected", b.what.c_str());
      rejects_ok = false;
    } catch (const TableError& e) {
      // expected_line is the 1-based file line (vector index k is file line k + 1)
      const bool line_ok = e.line == b.expected_line;
      rejects_ok = rejects_ok && line_ok;
      say("  %-20s rejected: %s%s", b.what.c_str(), e.what(), line_ok ? "" : "  <- unexpected line");
    }
  }
  const bool ok = worst == 0.0 && worst_eval <= 1e-12 && rejects_ok;
  say("V8 %s", verdict(ok));
  say("");
  return ok;
}

}  // namespace

int main(int argc, char** argv) {
  fs::path dir = D2_RESULTS_DIR;
  bool skip_v5 = false;
  const char* usage = "usage: d2_aero [results_dir] [--skip-v5]\n";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--skip-v5") {
      skip_v5 = true;
    } else if (a == "-h" || a == "--help") {
      std::fputs(usage, stdout);
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      std::fprintf(stderr, "d2_aero: unknown option %s\n%s", a.c_str(), usage);
      return 2;
    } else {
      dir = a;
    }
  }
  fs::create_directories(dir);
  try {
    say("D2 aerodynamic model validation (MODEL.md section 6)");
    say("");
    checks(dir);
    const bool r1 = v1(dir);
    const bool r2 = v2(dir);
    const bool r3 = v3(dir);
    const bool r4 = v4(dir);
    const bool r5 = skip_v5 ? false : v5(dir);
    const bool r6 = v6(dir);
    v7(dir);
    const bool r8 = v8(dir);
    say("== Verdicts ==");
    say("V1 %s, V2 %s, V3 %s, V4 %s, V5 %s, V6 %s, V7 reported, V8 %s", verdict(r1), verdict(r2),
        verdict(r3), verdict(r4), skip_v5 ? "SKIPPED" : verdict(r5), verdict(r6), verdict(r8));
    std::ofstream(dir / "summary.txt") << g_summary;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "d2_aero: %s\n", e.what());
    return 1;
  }
  return 0;
}
