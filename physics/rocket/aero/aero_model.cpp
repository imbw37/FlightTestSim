#include "aero_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <istream>
#include <numbers>
#include <ostream>
#include <sstream>

#include "taylor_maccoll.hpp"

namespace fts::d2 {
namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kGamma = 1.4;
constexpr double kSutherlandK = 110.4;   // MODEL.md 4.1 (US Standard Atmosphere 1976)
constexpr double kRecoveryFactor = 0.89; // TN 3391 table I
constexpr double kP0 = 101325.0;         // Pa, MODEL.md section 1 thrust relation

// ------------------------------- digitised tables --------------------------------------
// Every value below is copied from REFERENCES.md (figure readings stay figure readings).

// Jorgensen TR R-474 figure 1 (REFERENCES 1.8): crossflow drag coefficient Cdn vs Mn.
// Mn 0.7-1.0: the Ames extrapolated points (black circles) are used, not the Welsh dashed
// curve; they are the values consistent with Jorgensen's figures 5 and 6 (MODEL.md 7).
const std::vector<double> kCdnMn = {0.0,  0.25, 0.3,  0.4,  0.5,  0.6,  0.65, 0.7,
                                    0.8,  0.9,  1.0,  1.1,  1.2,  1.3,  1.4,  1.45,
                                    1.5,  1.7,  1.9,  2.1,  2.3,  2.5,  2.7,  2.9,
                                    3.1,  3.5,  3.9,  4.3,  4.65, 5.15, 5.4,  7.3};
const std::vector<double> kCdn = {1.20,  1.20, 1.22, 1.285, 1.37, 1.49, 1.555, 1.55,
                                  1.52,  1.56, 1.97, 1.79,  1.675, 1.55, 1.56, 1.54,
                                  1.53,  1.46, 1.42, 1.40,  1.37, 1.36, 1.35,  1.34,
                                  1.33,  1.315, 1.30, 1.28, 1.27, 1.26, 1.255, 1.255};

// Figure 2 (REFERENCES 1.8.1): Cdn vs crossflow Reynolds number for Mn <= 0.4. Figure
// readings: subcritical plateau, the mean of the Stack and Polhamus faired curves through
// the drag crisis, then the centre of the shaded spread (MODEL.md 7.2). Held outside.
const std::vector<double> kFig2Re = {1.0e5, 1.6e5, 2.0e5,  2.5e5, 3.0e5, 3.25e5, 3.5e5,
                                     3.78e5, 3.96e5, 4.11e5, 4.25e5, 4.36e5, 4.6e5, 5.0e5,
                                     6.0e5, 7.0e5, 8.0e5, 1.0e6, 1.2e6, 1.5e6, 2.0e6,
                                     3.0e6, 4.0e6, 5.0e6, 7.0e6, 1.0e7};
const std::vector<double> kFig2Cdn = {1.22, 1.22,  1.14, 1.045, 0.92, 0.85, 0.78,
                                      0.70, 0.60,  0.50, 0.40,  0.32, 0.25, 0.24,
                                      0.24, 0.25,  0.26, 0.30,  0.37, 0.405, 0.46,
                                      0.54, 0.58,  0.62, 0.64,  0.645};
constexpr double kFig2Plateau = 1.22;  // subcritical value of the same figure (as read)
// Lower and upper edges of the figure-2 shading (REFERENCES 1.8.1 table, same Re knots;
// below 4.6e5 the curve is the same drag-crisis mean as the centre). D3 sensitivity cases.
const std::vector<double> kFig2CdnLower = {1.22, 1.22,  1.14, 1.045, 0.92, 0.85, 0.78,
                                           0.70, 0.60,  0.50, 0.40,  0.32, 0.16, 0.16,
                                           0.155, 0.157, 0.165, 0.20, 0.29, 0.30, 0.335,
                                           0.41, 0.46,  0.49, 0.525, 0.525};
const std::vector<double> kFig2CdnUpper = {1.22, 1.22,  1.14, 1.045, 0.92, 0.85, 0.78,
                                           0.70, 0.60,  0.50, 0.40,  0.32, 0.315, 0.315,
                                           0.33, 0.345, 0.36, 0.40,  0.45, 0.51,  0.585,
                                           0.67, 0.70,  0.755, 0.75, 0.765};

// Figure 4 (REFERENCES 1.9): eta for a finite circular cylinder vs l/d, Re_n = 88,000.
const std::vector<double> kEta4LD = {1,  2,  3,  5,  6,  7,  9,  10, 11, 13, 15, 17,
                                     19, 20, 21, 23, 25, 27, 29, 31, 33, 35, 37, 40};
const std::vector<double> kEta4 = {0.54,  0.565, 0.59, 0.62,  0.63,  0.645, 0.67, 0.68,
                                   0.69,  0.70,  0.72, 0.73,  0.745, 0.75,  0.755, 0.765,
                                   0.775, 0.78,  0.785, 0.795, 0.80,  0.805, 0.81, 0.82};

// Figure 6 (REFERENCES 1.10): common eta(Mn) curve after the l/d = 10 and 12 curves merge
// (Mn >= 0.6); constant 1 beyond Mn = 1.45 (text: "eta probably can be assumed to be unity").
const std::vector<double> kEta6Mn = {0.6,  0.65, 0.75, 0.8,  0.85, 0.9,  0.95, 1.0,
                                     1.05, 1.1,  1.15, 1.25, 1.35, 1.45, 1.6};
const std::vector<double> kEta6 = {0.82,  0.86, 0.94,  0.99,  1.00,  0.99, 0.89, 0.77,
                                   0.845, 0.89, 0.935, 0.975, 0.99,  1.00, 1.00};
// Shape of the dashed low-Mn part of figure 6: fraction of the way from the figure-4 value
// (Mn = 0) to the merge value 0.82 (Mn = 0.6); mean of the l/d = 10 and l/d = 12 curves.
constexpr double kEtaMerge = 0.82;
const std::vector<double> kEtaLowMn = {0.0, 0.15, 0.25, 0.45, 0.55};
const std::vector<double> kEtaLowFrac = {0.0, 0.0458, 0.1196, 0.4643, 0.8095};

// Base suction -P_B (REFERENCES 5.A, 5.B). Hart RM L52E06 figure 8 configuration A for
// 0.68 <= M <= 1.06, then Love TN 3819 figure 18 mid-points of the two curves from M 1.4.
const std::vector<double> kBaseM = {0.68, 0.72, 0.78, 0.87, 0.92, 0.94, 0.96, 0.98, 1.02, 1.04,
                                    1.06, 1.4,  1.6,  1.8,  2.0,  2.2,  2.4,  2.6,  2.8,  3.0,
                                    3.4,  4.0,  4.4,  5.0,  5.6,  6.1,  7.0,  8.0};
const std::vector<double> kBase = {0.156,  0.156, 0.155, 0.153,  0.157, 0.163, 0.173,
                                   0.193,  0.233, 0.239, 0.239,  0.1785, 0.167, 0.158,
                                   0.1445, 0.133, 0.1215, 0.112, 0.103, 0.097, 0.079,
                                   0.064,  0.0565, 0.0475, 0.038, 0.0315, 0.0265, 0.019};
constexpr double kBaseLowMach = 0.156;  // M <= 0.68 [가정]

// TR 1307 chart 8 (REFERENCES 3.B): beta * CLa_W vs beta * A for taper 0, 1/2, 1.
const std::vector<double> kChartBA = {0.55, 0.8,  1.05, 1.3,  1.55, 1.8,  2.05, 2.55,
                                      3.05, 3.55, 4.05, 4.55, 5.05, 5.55, 6.05};
const std::vector<double> kChartT0 = {0.83, 1.18, 1.52, 1.83, 2.11, 2.39, 2.64, 3.07,
                                      3.44, 3.75, 4.00, 4.00, 4.00, 4.00, 4.00};
const std::vector<double> kChartT05 = {0.89, 1.35, 1.89, 2.38, 2.71, 2.96, 3.14, 3.39,
                                       3.53, 3.63, 3.69, 3.75, 3.79, 3.82, 3.84};
const std::vector<double> kChartT1 = {0.97, 1.48, 2.11, 2.48, 2.71, 2.88, 3.03, 3.22,
                                      3.35, 3.44, 3.51, 3.56, 3.60, 3.63, 3.66};

const Pchip& cdn_table() {
  static const Pchip p(kCdnMn, kCdn);
  return p;
}
const Pchip& eta4_table() {
  static const Pchip p(kEta4LD, kEta4);
  return p;
}
const Pchip& fig2_table() {
  static const Pchip p = [] {
    std::vector<double> lx;
    for (double re : kFig2Re) lx.push_back(std::log10(re));
    return Pchip(lx, kFig2Cdn);
  }();
  return p;
}
const Pchip& fig2_band_table(CrossflowBand band) {
  static const Pchip lower = [] {
    std::vector<double> lx;
    for (double re : kFig2Re) lx.push_back(std::log10(re));
    return Pchip(lx, kFig2CdnLower);
  }();
  static const Pchip upper = [] {
    std::vector<double> lx;
    for (double re : kFig2Re) lx.push_back(std::log10(re));
    return Pchip(lx, kFig2CdnUpper);
  }();
  if (band == CrossflowBand::Lower) return lower;
  if (band == CrossflowBand::Upper) return upper;
  return fig2_table();
}
const Pchip& base_table() {
  static const Pchip p(kBaseM, kBase);
  return p;
}
const std::array<Pchip, 3>& chart8() {
  static const std::array<Pchip, 3> p = {Pchip(kChartBA, kChartT0), Pchip(kChartBA, kChartT05),
                                         Pchip(kChartBA, kChartT1)};
  return p;
}

// Chart 8 row with the end extensions of MODEL.md 7: linear in beta*A below the first
// point (slender-wing behaviour), towards the Ackeret value 4 as 1/(beta*A) above the last.
double chart8_row(const Pchip& row, double ba) {
  const double lo = row.x().front(), hi = row.x().back();
  if (ba < lo) return row(lo) * ba / lo;
  if (ba > hi) return 4.0 - (4.0 - row(hi)) * hi / ba;
  return row(ba);
}

double chart8(double ba, double taper) {
  const auto& c = chart8();
  const double t = std::clamp(taper, 0.0, 1.0);
  if (t <= 0.5) {
    const double w = t / 0.5;
    return (1.0 - w) * chart8_row(c[0], ba) + w * chart8_row(c[1], ba);
  }
  const double w = (t - 0.5) / 0.5;
  return (1.0 - w) * chart8_row(c[1], ba) + w * chart8_row(c[2], ba);
}

void gauss_legendre(int n, std::vector<double>& x, std::vector<double>& w) {
  x.assign(n, 0.0);
  w.assign(n, 0.0);
  for (int i = 0; i < (n + 1) / 2; ++i) {
    double z = std::cos(kPi * (i + 0.75) / (n + 0.5));
    double pp = 0.0;
    for (int it = 0; it < 100; ++it) {
      double p1 = 1.0, p2 = 0.0;
      for (int j = 1; j <= n; ++j) {
        const double p3 = p2;
        p2 = p1;
        p1 = ((2.0 * j - 1.0) * z * p2 - (j - 1.0) * p3) / j;
      }
      pp = n * (z * p1 - p2) / (z * z - 1.0);
      const double z1 = z;
      z = z1 - p1 / pp;
      if (std::fabs(z - z1) < 1e-15) break;
    }
    x[i] = -z;
    x[n - 1 - i] = z;
    w[i] = w[n - 1 - i] = 2.0 / ((1.0 - z * z) * pp * pp);
  }
}

// Mach grid of the local-cone nose table (above M_start = max(1.5, M_att)). Denser near
// the start, where Cp at the tip changes fastest.
std::vector<double> local_cone_mach_grid() {
  std::vector<double> m;
  for (int k = 0; k <= 20; ++k) m.push_back(1.5 + 0.025 * k);
  for (int k = 1; k <= 20; ++k) m.push_back(2.0 + 0.05 * k);
  for (int k = 1; k <= 20; ++k) m.push_back(3.0 + 0.1 * k);
  for (int k = 1; k <= 20; ++k) m.push_back(5.0 + 0.25 * k);
  for (int k = 1; k <= 30; ++k) m.push_back(10.0 + 0.5 * k);
  return m;
}

constexpr int kNoseQuadrature = 24;

}  // namespace

// ------------------------------------- PCHIP -------------------------------------------
Pchip::Pchip(std::vector<double> xs, std::vector<double> ys) : x_(std::move(xs)), y_(std::move(ys)) {
  const std::size_t n = x_.size();
  if (n < 2 || y_.size() != n) throw std::invalid_argument("Pchip: need >= 2 knots");
  for (std::size_t i = 1; i < n; ++i)
    if (!(x_[i] > x_[i - 1])) throw std::invalid_argument("Pchip: x must increase");
  std::vector<double> h(n - 1), del(n - 1);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    h[i] = x_[i + 1] - x_[i];
    del[i] = (y_[i + 1] - y_[i]) / h[i];
  }
  d_.assign(n, 0.0);
  if (n == 2) {
    d_[0] = d_[1] = del[0];
    return;
  }
  for (std::size_t k = 1; k + 1 < n; ++k) {
    if (del[k - 1] * del[k] <= 0.0) {
      d_[k] = 0.0;
    } else {
      const double w1 = 2.0 * h[k] + h[k - 1], w2 = h[k] + 2.0 * h[k - 1];
      d_[k] = (w1 + w2) / (w1 / del[k - 1] + w2 / del[k]);
    }
  }
  auto edge = [](double h0, double h1, double m0, double m1) {
    double d = ((2.0 * h0 + h1) * m0 - h0 * m1) / (h0 + h1);
    auto sgn = [](double v) { return (v > 0) - (v < 0); };
    if (sgn(d) != sgn(m0)) {
      d = 0.0;
    } else if (sgn(m0) != sgn(m1) && std::fabs(d) > 3.0 * std::fabs(m0)) {
      d = 3.0 * m0;
    }
    return d;
  };
  d_[0] = edge(h[0], h[1], del[0], del[1]);
  d_[n - 1] = edge(h[n - 2], h[n - 3], del[n - 2], del[n - 3]);
}

double Pchip::derivative(double v) const {
  if (v < x_.front() || v > x_.back()) return 0.0;
  std::size_t i =
      static_cast<std::size_t>(std::upper_bound(x_.begin(), x_.end(), v) - x_.begin());
  i = std::min(std::max<std::size_t>(i, 1), x_.size() - 1) - 1;
  const double h = x_[i + 1] - x_[i];
  const double t = (v - x_[i]) / h;
  return ((6.0 * t * t - 6.0 * t) * (y_[i] - y_[i + 1])) / h +
         (3.0 * t * t - 4.0 * t + 1.0) * d_[i] + (3.0 * t * t - 2.0 * t) * d_[i + 1];
}

double Pchip::operator()(double v) const {
  if (v <= x_.front()) return y_.front();
  if (v >= x_.back()) return y_.back();
  const std::size_t i =
      static_cast<std::size_t>(std::upper_bound(x_.begin(), x_.end(), v) - x_.begin()) - 1;
  const double h = x_[i + 1] - x_[i];
  const double t = (v - x_[i]) / h;
  const double t2 = t * t, t3 = t2 * t;
  const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0, h10 = t3 - 2.0 * t2 + t;
  const double h01 = -2.0 * t3 + 3.0 * t2, h11 = t3 - t2;
  return h00 * y_[i] + h10 * h * d_[i] + h01 * y_[i + 1] + h11 * h * d_[i + 1];
}

// ------------------------------- building blocks ---------------------------------------
FinGeometry FinGeometry::defaults(double diameter) {
  return {1.5 * diameter, 0.5 * diameter, 0.75 * diameter, 1.0 * diameter, 0.03};
}

double nozzle_exit_area_from_thrust(double thrust_vac_N, double isp_vac_s, double isp_sl_s) {
  const double thrust_sl = thrust_vac_N * isp_sl_s / isp_vac_s;
  return (thrust_vac_N - thrust_sl) / kP0;
}

double nozzle_exit_area_vacuum_stage(double diameter) {
  return 0.8 * kPi * diameter * diameter / 4.0;
}

double skin_friction_incompressible(double reynolds) {
  // Solve 0.242 x = log10(Re) - 2 log10(x), x = 1/sqrt(Cf), by Newton's method
  // (the function is increasing and concave; start from Prandtl-Schlichting).
  const double lr = std::log10(reynolds);
  double x = 1.0 / std::sqrt(0.455 / std::pow(lr, 2.58));
  for (int i = 0; i < 30; ++i) {
    const double f = 0.242 * x + 2.0 * std::log10(x) - lr;
    const double fp = 0.242 + 2.0 / (x * std::numbers::ln10);
    const double dx = f / fp;
    x -= dx;
    if (std::fabs(dx) < 1e-13 * x) break;
  }
  return 1.0 / (x * x);
}

double skin_friction_compressible(double reynolds, double mach, double static_temperature_K) {
  const double m2 = mach * mach;
  const double tw = 1.0 + kRecoveryFactor * 0.5 * (kGamma - 1.0) * m2;  // adiabatic wall
  const double tp = 1.0 + 0.035 * m2 + 0.45 * (tw - 1.0);                // T'/T1, eq. (2)
  const double t1 = static_temperature_K;
  const double mu_ratio = std::pow(tp, 1.5) * (t1 + kSutherlandK) / (tp * t1 + kSutherlandK);
  const double r_prime = std::max(1e3, reynolds / (tp * mu_ratio));     // (C1)
  return skin_friction_incompressible(r_prime) / tp;                      // (C2), (C3)
}

double sutherland_viscosity(double t) { return 1.458e-6 * std::pow(t, 1.5) / (t + kSutherlandK); }

double reynolds_number(double density, double speed, double length, double temperature_K) {
  return density * speed * length / sutherland_viscosity(temperature_K);
}

double crossflow_drag_coefficient(double mn) { return cdn_table()(mn); }

double crossflow_reynolds_ratio(double re_n) {
  if (!(re_n > 0.0)) return 1.0;
  return fig2_table()(std::log10(re_n)) / kFig2Plateau;
}

double crossflow_reynolds_ratio(double re_n, CrossflowBand band) {
  if (band == CrossflowBand::Centre) return crossflow_reynolds_ratio(re_n);
  if (!(re_n > 0.0)) return 1.0;
  return fig2_band_table(band)(std::log10(re_n)) / kFig2Plateau;
}

double crossflow_reynolds_weight(double mn, double fade_start_mn, double fade_end_mn) {
  return 1.0 - smoothstep((mn - fade_start_mn) / (fade_end_mn - fade_start_mn));
}

namespace {
// Figure-1 value c with the Reynolds ratio applied at weight w (MODEL.md 7.2-1).
double apply_reynolds_effect(double c, double w, double re_n,
                             CrossflowBand band = CrossflowBand::Centre) {
  if (w <= 0.0) return c;
  return c * (1.0 - w * (1.0 - crossflow_reynolds_ratio(re_n, band)));
}
}  // namespace

double crossflow_drag_coefficient(double mn, double re_n, double fade_start_mn,
                                  double fade_end_mn) {
  return apply_reynolds_effect(cdn_table()(mn),
                               crossflow_reynolds_weight(mn, fade_start_mn, fade_end_mn), re_n);
}

double eta_figure4(double ld) { return eta4_table()(ld); }

Pchip eta_curve(double ld) {
  const double e0 = eta_figure4(ld);
  std::vector<double> x, y;
  for (std::size_t i = 0; i < kEtaLowMn.size(); ++i) {
    x.push_back(kEtaLowMn[i]);
    y.push_back(e0 + kEtaLowFrac[i] * (kEtaMerge - e0));
  }
  x.insert(x.end(), kEta6Mn.begin(), kEta6Mn.end());
  y.insert(y.end(), kEta6.begin(), kEta6.end());
  return Pchip(x, y);
}

double base_suction(double mach) {
  if (mach <= kBaseM.front()) return kBaseLowMach;
  if (mach <= kBaseM.back()) return base_table()(mach);
  // M > 8: k * 2/(gamma M^2), k matched to the Love value at M = 8 [가정]
  const double m8 = kBaseM.back();
  const double k = kBase.back() / (2.0 / (kGamma * m8 * m8));
  return k * 2.0 / (kGamma * mach * mach);
}

// Tabulated noses use the ogive relation (4-43) [가정, MODEL.md 7.2].
double nose_pressure_ca_mach1(NoseShape shape, double fineness) {
  return shape == NoseShape::Cone ? 0.88 / std::pow(fineness + 0.7, 1.29)   // (4-42)
                                  : 0.88 / std::pow(fineness + 1.0, 2.22);  // (4-43)
}

double fin_lift_slope_subsonic(double mach, double ar, double cos_gc) {
  const double beta = std::sqrt(std::max(0.0, 1.0 - mach * mach));
  const double q = beta * ar / cos_gc;
  return 2.0 * kPi * ar / (2.0 + std::sqrt(4.0 + q * q));  // Barrowman 3-6 (wing alone)
}

double fin_lift_slope_supersonic(double mach, double ar, double taper) {
  const double beta = std::sqrt(std::fabs(mach * mach - 1.0));
  const double ba = beta * ar;
  const double lo = kChartBA.front();
  if (ba < lo) return chart8(lo, taper) / lo * ar;  // (beta CLa)/beta with the linear part
  return chart8(ba, taper) / beta;
}

double interference_k_wb(double t) {
  if (t <= 1e-12) return 1.0;
  const double u = 1.0 / t - t;
  const double brace = (1.0 + t * t * t * t) * (0.5 * std::atan(0.5 * u) + 0.25 * kPi) -
                       t * t * (u + 2.0 * std::atan(t));
  return (2.0 / kPi) * brace / ((1.0 - t) * (1.0 - t));
}

double interference_k_bw(double t) {
  if (t <= 1e-12) return 0.0;
  const double u = 1.0 / t - t;
  const double brace = (1.0 + t * t * t * t) * (0.5 * std::atan(0.5 * u) + 0.25 * kPi) -
                       t * t * (u + 2.0 * std::atan(t));
  return ((1.0 - t * t) * (1.0 - t * t) - (2.0 / kPi) * brace) / ((1.0 - t) * (1.0 - t));
}

double smoothstep(double x) {
  const double t = std::clamp(x, 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

// -------------------------------------- model ------------------------------------------
AeroModel::AeroModel(const AeroGeometry& geom, const AeroOptions& options)
    : g_(geom), opt_(options) {
  const double D = g_.diameter, L = g_.length, Ln = g_.nose_length;
  if (!(D > 0 && L > 0 && Ln > 0 && Ln <= L))
    throw std::invalid_argument("AeroModel: need D > 0, L > 0, 0 < Ln <= L");
  if (!(opt_.reynolds_fade_start_mn < opt_.reynolds_fade_end_mn))
    throw std::invalid_argument("AeroModel: need reynolds_fade_start_mn < reynolds_fade_end_mn");
  const double R = 0.5 * D;
  const double S = kPi * R * R;
  d_.reference_area = S;
  const double f = Ln / D;

  if (g_.nose_shape == NoseShape::TangentOgive) {
    // Jorgensen appendix C, eqs. C1-C5 (lengths in units of d)
    const double rr = f * f + 0.25;  // ogive arc radius / d
    const double ap = f * std::sqrt(rr * rr - f * f) + rr * rr * std::asin(f / rr) -
                      2.0 * f * (rr - 0.5);
    const double vol = kPi * (2.0 / 3.0 * f * f * f - ap * (rr - 0.5));
    const double xc = f - (2.0 / 3.0 * (rr * rr * rr - std::pow(rr * rr - f * f, 1.5)) -
                           f * f * (rr - 0.5)) / ap;
    const double as = 2.0 * kPi * rr * ((rr - 0.5) * std::asin(-f / rr) + f);
    d_.nose_planform_area = ap * D * D;
    d_.nose_volume = vol * D * D * D;
    d_.nose_planform_centroid = xc * D;
    d_.nose_wetted_area = as * D * D;
    d_.nose_tip_half_angle_rad = std::asin(f / rr);
    ogive_radius_ = rr * D;
  } else if (g_.nose_shape == NoseShape::Tabulated) {
    // User contour, PCHIP r(x); integrals by Gauss-Legendre per knot interval (exact for
    // the polynomial ones, the wetted area has a square root).
    const auto& pp = g_.nose_profile;
    if (pp.size() < 2 || pp.front().x != 0.0 || pp.front().r != 0.0 ||
        std::fabs(pp.back().x - Ln) > 1e-9 * Ln || std::fabs(pp.back().r - R) > 1e-6 * R)
      throw std::invalid_argument("AeroModel: nose profile must run from (0,0) to (Ln, D/2)");
    std::vector<double> xs, rs;
    for (std::size_t i = 0; i < pp.size(); ++i) {
      if (i > 0 && !(pp[i].x > pp[i - 1].x && pp[i].r >= pp[i - 1].r))
        throw std::invalid_argument("AeroModel: nose profile x must increase, r must not fall");
      xs.push_back(pp[i].x);
      rs.push_back(pp[i].r);
    }
    profile_ = Pchip(xs, rs);
    std::vector<double> gx, gw;
    gauss_legendre(8, gx, gw);
    double ap = 0, mom = 0, vol = 0, as = 0, tip = 0;
    for (std::size_t i = 0; i + 1 < xs.size(); ++i) {
      const double mid = 0.5 * (xs[i] + xs[i + 1]), half = 0.5 * (xs[i + 1] - xs[i]);
      for (std::size_t q = 0; q < gx.size(); ++q) {
        const double x = mid + half * gx[q], w = half * gw[q];
        const double r = profile_(x), dr = profile_.derivative(x);
        ap += w * 2.0 * r;
        mom += w * 2.0 * r * x;
        vol += w * kPi * r * r;
        as += w * 2.0 * kPi * r * std::sqrt(1.0 + dr * dr);
      }
      for (int k = 0; k <= 64; ++k)  // largest local surface angle
        tip = std::max(tip, std::atan(profile_.derivative(xs[i] + (xs[i + 1] - xs[i]) * k / 64.0)));
    }
    d_.nose_planform_area = ap;
    d_.nose_planform_centroid = mom / ap;
    d_.nose_volume = vol;
    d_.nose_wetted_area = as;
    d_.nose_tip_half_angle_rad = tip;
  } else {
    d_.nose_planform_area = D * Ln / 2.0;
    d_.nose_volume = kPi * D * D * Ln / 12.0;
    d_.nose_planform_centroid = 2.0 * Ln / 3.0;
    d_.nose_wetted_area = kPi * R * std::sqrt(R * R + Ln * Ln);
    d_.nose_tip_half_angle_rad = std::atan(R / Ln);
  }
  const double lc = L - Ln;  // cylinder length
  d_.body_planform_area = d_.nose_planform_area + D * lc;
  d_.body_planform_centroid = (d_.nose_planform_area * d_.nose_planform_centroid +
                               D * lc * (Ln + 0.5 * lc)) / d_.body_planform_area;
  d_.body_volume = d_.nose_volume + S * lc;
  d_.body_wetted_area = d_.nose_wetted_area + kPi * D * lc;
  d_.x_potential = L - d_.body_volume / S;  // eq. 2.13/2.15 with A_b = S
  d_.length_over_diameter = L / D;
  d_.eta_low_mach = eta_figure4(d_.length_over_diameter);
  eta_ = eta_curve(d_.length_over_diameter);

  // Nose pressure drag table (MODEL.md 4.3)
  d_.attachment_mach = attachment_mach(d_.nose_tip_half_angle_rad, kGamma);
  d_.local_cone_start_mach = std::max(1.5, d_.attachment_mach);
  d_.nose_ca_mach1 = nose_pressure_ca_mach1(g_.nose_shape, f);
  std::vector<double> mx = {0.8, 0.9, 1.0}, my = {0.0, 0.0, d_.nose_ca_mach1};
  const double m0 = d_.local_cone_start_mach;
  for (double m : {m0, m0 + 0.005, m0 + 0.0125}) {
    mx.push_back(m);
    my.push_back(local_cone_ca(m));
  }
  for (double m : local_cone_mach_grid()) {
    if (m <= m0 + 0.02) continue;
    mx.push_back(m);
    my.push_back(local_cone_ca(m));
  }
  nose_ca_ = Pchip(mx, my);

  // Fins (MODEL.md section 3)
  if (g_.fins) {
    const FinGeometry& fin = *g_.fins;
    const double cr = fin.root_chord, ct = fin.tip_chord, s = fin.span, xt = fin.sweep_length;
    if (!(cr > 0 && ct >= 0 && s > 0 && cr <= L))
      throw std::invalid_argument("AeroModel: bad fin geometry");
    d_.has_fins = true;
    d_.fin_area = 0.5 * (cr + ct) * s;
    d_.fin_aspect_ratio = 2.0 * s * s / d_.fin_area;  // Barrowman AR (REFERENCES 3.A)
    d_.fin_taper = ct / cr;
    d_.fin_midchord_sweep_rad = std::atan((xt + 0.5 * ct - 0.5 * cr) / s);
    d_.fin_r_over_s = R / (R + s);
    d_.k_wb = interference_k_wb(d_.fin_r_over_s);
    d_.k_bw = interference_k_bw(d_.fin_r_over_s);
    d_.fin_root_le = L - cr;
    const double y_ma = s / 3.0 * (cr + 2.0 * ct) / (cr + ct);
    d_.fin_mac_le_offset = y_ma * xt / s;
    d_.fin_mac = 2.0 / 3.0 * (cr + ct - cr * ct / (cr + ct));
    d_.fin_x_cp_subsonic = d_.fin_root_le + d_.fin_mac_le_offset + 0.25 * d_.fin_mac;  // 3-30
    d_.fin_wetted_area = 4.0 * 2.0 * d_.fin_area;
    d_.fin_mean_chord = 0.5 * (cr + ct);
    fin_area_ratio_ = 2.0 * d_.fin_area / S;
    fin_wet_ratio_ = d_.fin_wetted_area / S;
    fin_chord_ratio_ = d_.fin_mean_chord / L;
  }
}

double AeroModel::local_cone_ca(double mach) const {
  const ConeLimit limit = max_cone_angle(mach, kGamma);
  const double tip = d_.nose_tip_half_angle_rad;
  if (g_.nose_shape == NoseShape::Cone) return cone_flow(mach, tip, limit, kGamma).cp;
  if (g_.nose_shape == NoseShape::Tabulated) {
    // CA = (1/S) int Cp(theta(x)) 2 pi r r' dx, theta = atan(r'), Gauss-Legendre 6 per
    // knot interval. theta is capped at the sampled maximum (the attachment limit at M_att).
    std::vector<double> gx, gw;
    gauss_legendre(6, gx, gw);
    const std::vector<double>& xs = profile_.x();
    double sum = 0.0;
    for (std::size_t i = 0; i + 1 < xs.size(); ++i) {
      const double mid = 0.5 * (xs[i] + xs[i + 1]), half = 0.5 * (xs[i + 1] - xs[i]);
      for (std::size_t q = 0; q < gx.size(); ++q) {
        const double x = mid + half * gx[q];
        const double r = profile_(x), dr = profile_.derivative(x);
        const double th = std::min(std::atan(dr), std::min(tip, limit.cone_angle_rad));
        if (th <= 0.0) continue;
        sum += half * gw[q] * 2.0 * kPi * r * dr / d_.reference_area *
               cone_flow(mach, th, limit, kGamma).cp;
      }
    }
    return sum;
  }
  // Tangent ogive: local slope theta runs from tip (x = 0) to 0 (shoulder). With rho the
  // arc radius, r = rho cos(theta) - (rho - R) and dr = -rho sin(theta) d(theta), so
  // CA = (1/S) int_0^tip Cp(theta) 2 pi r rho sin(theta) d(theta).
  struct Rule {
    std::vector<double> x, w;
  };
  static const Rule rule = [] {
    Rule r;
    gauss_legendre(kNoseQuadrature, r.x, r.w);
    return r;
  }();
  const std::vector<double>& gx = rule.x;
  const std::vector<double>& gw = rule.w;
  const double rho = ogive_radius_, R = 0.5 * g_.diameter, S = d_.reference_area;
  double sum = 0.0;
  for (int q = 0; q < kNoseQuadrature; ++q) {
    const double th = 0.5 * tip * (gx[q] + 1.0);
    const double r = rho * std::cos(th) - (rho - R);
    const double weight = 2.0 * kPi * r * rho * std::sin(th) / S;
    sum += 0.5 * tip * gw[q] * weight * cone_flow(mach, th, limit, kGamma).cp;
  }
  return sum;
}

AeroBreakdown AeroModel::breakdown(double mach, double alpha_rad, double reynolds_L,
                                   bool engine_on, double static_temperature_K) const {
  AeroBreakdown b;
  b.mach = mach;
  b.alpha_rad = alpha_rad;
  b.reynolds_L = reynolds_L;
  b.static_temperature_K = static_temperature_K;
  b.engine_on = engine_on;
  const double M = std::max(0.0, mach);
  const double a = std::fabs(alpha_rad);
  const double S = d_.reference_area;

  // Axial force at alpha = 0 (MODEL.md section 4)
  b.cf_body = skin_friction_compressible(reynolds_L, M, static_temperature_K);
  b.ca0_friction_body = b.cf_body * d_.body_wetted_area / S;
  if (d_.has_fins) {
    b.ca0_friction_fins =
        skin_friction_compressible(reynolds_L * fin_chord_ratio_, M, static_temperature_K) *
        fin_wet_ratio_;
  }
  b.base_suction = base_suction(M);
  const double base_area = std::max(0.0, 1.0 - (engine_on ? g_.nozzle_exit_area / S : 0.0));
  b.ca0_base = b.base_suction * base_area;
  b.ca0_nose_pressure = nose_ca_(M);
  b.ca0 = b.ca0_friction_body + b.ca0_friction_fins + b.ca0_base + b.ca0_nose_pressure;
  const double ca = std::cos(a);
  b.ca = b.ca0 * ca * ca;  // Jorgensen eq. 2.18

  // Normal force (MODEL.md sections 2 and 3)
  const double sa = std::sin(a);
  b.cn_potential = std::sin(2.0 * a) * std::cos(0.5 * a);  // A_b / S = 1
  b.crossflow_mach = M * sa;
  b.eta = eta_(b.crossflow_mach);
  b.crossflow_reynolds = reynolds_L * (g_.diameter / g_.length) * sa;
  b.cdn_subcritical = crossflow_drag_coefficient(b.crossflow_mach);
  b.cdn = b.cdn_subcritical;
  if (opt_.crossflow_reynolds_effect) {
    b.reynolds_weight = crossflow_reynolds_weight(b.crossflow_mach, opt_.reynolds_fade_start_mn,
                                                  opt_.reynolds_fade_end_mn);
    b.cdn = apply_reynolds_effect(b.cdn_subcritical, b.reynolds_weight, b.crossflow_reynolds,
                                  opt_.crossflow_band);
  }
  b.cn_viscous = b.eta * b.cdn * (d_.body_planform_area / S) * sa * sa;
  b.x_potential = d_.x_potential;
  b.x_viscous = d_.body_planform_centroid;
  if (d_.has_fins) {
    const double w = smoothstep((M - 0.8) / 0.4);  // transonic blend [가정]
    const double ar = d_.fin_aspect_ratio;
    double cla = 0.0, x_sup = 0.0;
    if (w < 1.0)
      cla += (1.0 - w) * fin_lift_slope_subsonic(M, ar, std::cos(d_.fin_midchord_sweep_rad));
    if (w > 0.0) {
      cla += w * fin_lift_slope_supersonic(M, ar, d_.fin_taper);
      // Supersonic centre of pressure: TR 1307 eq. (63) applied on the mean aerodynamic
      // chord; below beta*A = 1 a linear ramp to the leading edge [가정, MODEL.md 7].
      const double ba = std::sqrt(std::fabs(M * M - 1.0)) * ar;
      const double k = ba >= 1.0 ? (3.0 * ba - 2.0) / (6.0 * ba - 3.0) : ba / 3.0;
      x_sup = d_.fin_root_le + d_.fin_mac_le_offset + k * d_.fin_mac;
    }
    b.fin_cla_wing = cla;
    b.fin_cna_total = (d_.k_wb + d_.k_bw) * cla * fin_area_ratio_;
    b.cn_fins = b.fin_cna_total * a;  // linear in alpha [가정]
    b.x_fins = (1.0 - w) * d_.fin_x_cp_subsonic + w * x_sup;
  }
  b.cn = b.cn_potential + b.cn_viscous + b.cn_fins;
  if (a > 0.0 && b.cn > 0.0) {
    b.xcp = (b.cn_potential * b.x_potential + b.cn_viscous * b.x_viscous +
             b.cn_fins * b.x_fins) / b.cn;
  } else {  // alpha -> 0 limit: slopes 2 (body) and fin_cna_total
    b.xcp = (2.0 * b.x_potential + b.fin_cna_total * b.x_fins) / (2.0 + b.fin_cna_total);
  }
  return b;
}

double AeroModel::crossflow_cdn(double crossflow_mach, double crossflow_reynolds) const {
  const double c = crossflow_drag_coefficient(std::max(0.0, crossflow_mach));
  if (!opt_.crossflow_reynolds_effect) return c;
  const double w = crossflow_reynolds_weight(crossflow_mach, opt_.reynolds_fade_start_mn,
                                             opt_.reynolds_fade_end_mn);
  return apply_reynolds_effect(c, w, crossflow_reynolds, opt_.crossflow_band);
}

AeroCoefficients AeroModel::evaluate(double mach, double alpha_rad, double reynolds_L,
                                     bool engine_on, double static_temperature_K) const {
  const AeroBreakdown b = breakdown(mach, alpha_rad, reynolds_L, engine_on, static_temperature_K);
  return {b.ca, b.cn, b.xcp};
}

// ------------------------------------ table --------------------------------------------
TableError::TableError(int line_number, const std::string& message)
    : std::runtime_error("line " + std::to_string(line_number) + ": " + message),
      line(line_number) {}

namespace {
std::string trim(const std::string& s) {
  const auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) return {};
  const auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

double parse_number(const std::string& field, int line_no, const char* name) {
  const std::string t = trim(field);
  if (t.empty()) throw TableError(line_no, std::string("empty value for ") + name);
  char* end = nullptr;
  const double v = std::strtod(t.c_str(), &end);
  if (end != t.c_str() + t.size() || !std::isfinite(v))
    throw TableError(line_no, std::string("not a finite number for ") + name + ": '" + t + "'");
  return v;
}

std::size_t bracket(const std::vector<double>& x, double v) {
  if (v <= x.front()) return 0;
  if (v >= x.back()) return x.size() - 2;
  return static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), v) - x.begin()) - 1;
}
}  // namespace

AeroTable AeroTable::read_csv(std::istream& in) {
  AeroTable t;
  std::string line;
  int line_no = 0;
  if (!std::getline(in, line)) throw TableError(1, "empty file (header expected)");
  ++line_no;
  if (trim(line) != "mach,alpha_deg,ca,cn,xcp_m")
    throw TableError(line_no, "header must be 'mach,alpha_deg,ca,cn,xcp_m'");
  std::size_t in_block = 0;  // rows seen in the current Mach block
  bool first_block = true;
  int block_start_line = 0;
  auto close_block = [&](int at_line) {
    if (first_block) {
      if (t.alpha_deg_.size() < 2)
        throw TableError(at_line, "need at least two angles of attack per Mach number");
      first_block = false;
    } else if (in_block != t.alpha_deg_.size()) {
      throw TableError(at_line, "Mach " + std::to_string(t.mach_.back()) + " (block from line " +
                                    std::to_string(block_start_line) + ") has " +
                                    std::to_string(in_block) + " of " +
                                    std::to_string(t.alpha_deg_.size()) +
                                    " angles of attack (missing cell)");
    }
  };
  bool saw_blank = false;
  while (std::getline(in, line)) {
    ++line_no;
    const std::string s = trim(line);
    if (s.empty()) {
      saw_blank = true;
      continue;
    }
    if (saw_blank) throw TableError(line_no, "data after a blank line");
    std::vector<std::string> f;
    std::stringstream ss(s);
    std::string item;
    while (std::getline(ss, item, ',')) f.push_back(item);
    if (!s.empty() && s.back() == ',') f.push_back("");
    if (f.size() != 5)
      throw TableError(line_no, "expected 5 comma-separated fields, got " + std::to_string(f.size()));
    const double m = parse_number(f[0], line_no, "mach");
    const double ad = parse_number(f[1], line_no, "alpha_deg");
    const AeroCoefficients c{parse_number(f[2], line_no, "ca"), parse_number(f[3], line_no, "cn"),
                             parse_number(f[4], line_no, "xcp_m")};
    if (t.mach_.empty() || m != t.mach_.back()) {
      if (!t.mach_.empty()) {
        if (!(m > t.mach_.back()))
          throw TableError(line_no, "Mach numbers must be ascending (blocks sorted by Mach)");
        close_block(line_no - 1);
      }
      t.mach_.push_back(m);
      in_block = 0;
      block_start_line = line_no;
    }
    if (first_block) {
      if (!t.alpha_deg_.empty() && !(ad > t.alpha_deg_.back()))
        throw TableError(line_no, "angles of attack must be ascending within a Mach block");
      t.alpha_deg_.push_back(ad);
    } else {
      if (in_block >= t.alpha_deg_.size())
        throw TableError(line_no, "more angles of attack than in the first Mach block");
      if (ad != t.alpha_deg_[in_block])
        throw TableError(line_no, "angle of attack " + trim(f[1]) +
                                      " does not match the grid (expected " +
                                      std::to_string(t.alpha_deg_[in_block]) +
                                      "; missing, extra or unsorted cell)");
    }
    t.values_.push_back(c);
    ++in_block;
  }
  if (t.mach_.empty()) throw TableError(line_no, "no data rows");
  close_block(line_no);
  if (t.mach_.size() < 2) throw TableError(line_no, "need at least two Mach numbers");
  return t;
}

AeroTable AeroTable::read_csv_file(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot open table file: " + path);
  return read_csv(in);
}

AeroCoefficients AeroTable::evaluate(double mach_number, double alpha_rad) const {
  const double ad = std::fabs(alpha_rad) / kRadPerDeg;
  const double m = std::clamp(mach_number, mach_.front(), mach_.back());
  const double a = std::clamp(ad, alpha_deg_.front(), alpha_deg_.back());
  const std::size_t i = bracket(mach_, m), j = bracket(alpha_deg_, a);
  const double u = (m - mach_[i]) / (mach_[i + 1] - mach_[i]);
  const double v = (a - alpha_deg_[j]) / (alpha_deg_[j + 1] - alpha_deg_[j]);
  const AeroCoefficients& c00 = at(i, j);
  const AeroCoefficients& c01 = at(i, j + 1);
  const AeroCoefficients& c10 = at(i + 1, j);
  const AeroCoefficients& c11 = at(i + 1, j + 1);
  auto mix = [&](double p00, double p01, double p10, double p11) {
    return (1 - u) * (1 - v) * p00 + (1 - u) * v * p01 + u * (1 - v) * p10 + u * v * p11;
  };
  return {mix(c00.ca, c01.ca, c10.ca, c11.ca), mix(c00.cn, c01.cn, c10.cn, c11.cn),
          mix(c00.xcp_m, c01.xcp_m, c10.xcp_m, c11.xcp_m)};
}

void write_table_csv(std::ostream& out, const AeroModel& model, const std::vector<double>& mach,
                     const std::vector<double>& alpha_deg, double reynolds_L, bool engine_on,
                     double static_temperature_K) {
  out << "mach,alpha_deg,ca,cn,xcp_m\n" << std::setprecision(17);
  for (double m : mach) {
    for (double ad : alpha_deg) {
      const AeroCoefficients c =
          model.evaluate(m, ad * kRadPerDeg, reynolds_L, engine_on, static_temperature_K);
      out << m << ',' << ad << ',' << c.ca << ',' << c.cn << ',' << c.xcp_m << '\n';
    }
  }
}

}  // namespace fts::d2
