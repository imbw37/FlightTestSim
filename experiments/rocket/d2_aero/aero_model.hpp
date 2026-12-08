#pragma once
// D2 engineering aerodynamic model (experiment for decision 0005).
// Specification: MODEL.md in this folder; sources and digitised tables: REFERENCES.md.
//
// Usage: construct AeroModel once per shape (precomputes the per-shape tables; the
// Taylor-Maccoll nose table takes a fraction of a second), then call evaluate() as often
// as needed (cheap, thread-safe: evaluate() is const and touches no shared state).
//
// Conventions: SI units; reference area S = pi D^2 / 4; x_cp measured from the nose tip
// [m]; alpha is the total angle of attack (0..15 deg is the validated range).
#include <cstddef>
#include <iosfwd>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace fts::d2 {

// ---------------------------------------------------------------------------------------
// Monotone piecewise-cubic Hermite interpolation (PCHIP, Fritsch-Carlson slopes with the
// same interior and end-point rules as scipy.interpolate.PchipInterpolator).
// Outside the knot range the end values are held (MODEL.md: "표 범위를 넘으면 마지막 값").
class Pchip {
 public:
  Pchip() = default;
  Pchip(std::vector<double> xs, std::vector<double> ys);  // xs strictly increasing, >= 2 knots
  double operator()(double v) const;
  double derivative(double v) const;  // d/dx of the interpolant (0 outside the knot range)
  const std::vector<double>& x() const { return x_; }
  const std::vector<double>& y() const { return y_; }

 private:
  std::vector<double> x_, y_, d_;
};

// ---------------------------------------------------------------------------------------
// Geometry input (MODEL.md section 1)
// Tabulated: user contour (MODEL.md 7.2), radius from the tip, interpolated with PCHIP.
enum class NoseShape { TangentOgive, Cone, Tabulated };

struct ProfilePoint {
  double x;  // distance from the nose tip [m]
  double r;  // body radius [m]
};

struct FinGeometry {  // four fins, trailing edge of the root chord at the body base
  double root_chord;    // c_r [m]
  double tip_chord;     // c_t [m]
  double span;          // s, exposed span measured from the body surface [m]
  double sweep_length;  // x_t, root leading edge to tip leading edge, along the axis [m]
  double thickness_ratio = 0.03;  // t/c, rectangular section (not used by the force model)
  static FinGeometry defaults(double diameter);  // 1.5D, 0.5D, 0.75D, 1.0D, t/c 0.03
};

struct AeroGeometry {
  double diameter = 0;     // D [m]
  double length = 0;       // L, nose tip to base [m]
  double nose_length = 0;  // Ln [m]
  NoseShape nose_shape = NoseShape::TangentOgive;
  // NoseShape::Tabulated only: points from (0, 0) to (Ln, D/2), x increasing, r
  // non-decreasing (needed by the local-cone method). Ignored for the other shapes.
  std::vector<ProfilePoint> nose_profile;
  std::optional<FinGeometry> fins;
  double nozzle_exit_area = 0;  // A_e [m^2], removed from the base area when engine_on
};

// A_e from vacuum and sea-level thrust: A_e = (F_vac - F_sl) / 101325 (MODEL.md section 1).
double nozzle_exit_area_from_thrust(double thrust_vac_N, double isp_vac_s, double isp_sl_s);
// Vacuum-only stage: nozzle assumed inside the body diameter, A_e = 0.8 S [가정].
double nozzle_exit_area_vacuum_stage(double diameter);

// ---------------------------------------------------------------------------------------
struct AeroCoefficients {
  double ca;     // axial force coefficient (body axis, positive rearward)
  double cn;     // normal force coefficient (>= 0 for alpha >= 0)
  double xcp_m;  // centre of pressure from the nose tip [m]
};

// Every term of one evaluation, for validation and reporting.
struct AeroBreakdown {
  double mach = 0, alpha_rad = 0, reynolds_L = 0, static_temperature_K = 0;
  bool engine_on = false;
  // axial force at alpha = 0 and its parts
  double ca0 = 0, ca0_friction_body = 0, ca0_friction_fins = 0, ca0_base = 0,
         ca0_nose_pressure = 0;
  double base_suction = 0;  // -P_B, engine-off base pressure coefficient with sign flipped
  double cf_body = 0;       // compressible mean skin-friction coefficient, body
  double ca = 0;
  // normal force and its parts
  double cn = 0, cn_potential = 0, cn_viscous = 0, cn_fins = 0;
  double crossflow_mach = 0, eta = 0, cdn = 0;
  double crossflow_reynolds = 0;  // Re_n = Re_L (D/L) sin(alpha)
  double cdn_subcritical = 0;     // figure 1 value (no Reynolds effect)
  double reynolds_weight = 0;     // w(Mn): 1 for Mn <= 0.4, 0 for Mn >= 0.6 (MODEL.md 7.2)
  double fin_cla_wing = 0;    // lift-curve slope of the exposed fin pair (wing alone) [1/rad]
  double fin_cna_total = 0;   // (K_W(B) + K_B(W)) * CLa_W * 2 A_f / S [1/rad]
  // centres of pressure from the nose tip [m]
  double x_potential = 0, x_viscous = 0, x_fins = 0, xcp = 0;
};

// Per-shape derived quantities (for reports).
struct AeroDerived {
  double reference_area = 0;            // S
  double nose_planform_area = 0;        // Ap of the nose
  double nose_planform_centroid = 0;    // from the tip
  double nose_volume = 0;
  double nose_wetted_area = 0;
  double nose_tip_half_angle_rad = 0;   // largest local surface angle on the nose
  double body_planform_area = 0;        // Ap of nose + cylinder
  double body_planform_centroid = 0;    // xc from the tip
  double body_volume = 0;
  double body_wetted_area = 0;          // nose + cylinder (no base)
  double x_potential = 0;               // L - V/A_b (potential-term centre of pressure)
  double length_over_diameter = 0;      // l/d used for eta (figure 4)
  double eta_low_mach = 0;              // eta at Mn = 0 (figure 4 value)
  double attachment_mach = 0;           // M_att (tip angle = cone attachment limit)
  double local_cone_start_mach = 0;     // max(1.5, M_att)
  double nose_ca_mach1 = 0;             // Barrowman 4-42 / 4-43 at M = 1
  // fins
  bool has_fins = false;
  double fin_area = 0, fin_aspect_ratio = 0, fin_taper = 0, fin_midchord_sweep_rad = 0;
  double fin_r_over_s = 0, k_wb = 0, k_bw = 0;
  double fin_x_cp_subsonic = 0;         // Barrowman 3-30
  double fin_mac = 0, fin_mac_le_offset = 0, fin_root_le = 0;
  double fin_wetted_area = 0, fin_mean_chord = 0;
};

inline constexpr double kDefaultStaticTemperatureK = 216.65;  // see MODEL.md section 7

// Mach fade of the crossflow Reynolds effect (MODEL.md 7.2-1, 7.2-5): full effect for
// Mn <= start, none for Mn >= end, 3x^2 - 2x^3 in between. The end was 0.5 before 7.2-5.
inline constexpr double kReynoldsFadeStartMn = 0.4;
inline constexpr double kReynoldsFadeEndMn = 0.6;

// Which curve of Jorgensen figure 2 is used above the drag crisis (Re_n >= 4.6e5): the
// centre of the shading (default, MODEL.md 7.2-1) or its lower / upper edge (REFERENCES
// 1.8.1 table). The edges exist for the D3 sensitivity cases (MODEL.md 7.3).
enum class CrossflowBand { Centre, Lower, Upper };

struct AeroOptions {
  // MODEL.md 7.2: Cdn depends on the crossflow Reynolds number (Jorgensen figure 2).
  // false reproduces section 2 as first specified (figure 1 only); kept for comparisons.
  bool crossflow_reynolds_effect = true;
  // Fade limits in Mn (start < end). Changing them is for comparisons and sensitivity cases.
  double reynolds_fade_start_mn = kReynoldsFadeStartMn;
  double reynolds_fade_end_mn = kReynoldsFadeEndMn;
  CrossflowBand crossflow_band = CrossflowBand::Centre;
};
inline constexpr double kRadPerDeg = 3.14159265358979323846 / 180.0;  // tables use degrees

class AeroModel {
 public:
  explicit AeroModel(const AeroGeometry& geom, const AeroOptions& options = {});

  // MODEL.md: evaluate(M, alpha, Re_L, engine_on) -> {CA, CN, x_cp}.
  // reynolds_L = rho V L / mu with L the body length. static_temperature_K only enters the
  // T' compressibility correction of skin friction (Sutherland ratio); see MODEL.md 7.
  AeroCoefficients evaluate(double mach, double alpha_rad, double reynolds_L, bool engine_on,
                            double static_temperature_K = kDefaultStaticTemperatureK) const;

  AeroBreakdown breakdown(double mach, double alpha_rad, double reynolds_L, bool engine_on,
                          double static_temperature_K = kDefaultStaticTemperatureK) const;

  // Viscous crossflow terms with this model's l/d and options (used by the D3 distributed
  // model, MODEL.md 7.3): eta(Mn) and Cdn(Mn, Re_n), Re_n = Re_L (D/L) sin(alpha).
  double eta(double crossflow_mach) const { return eta_(crossflow_mach); }
  double crossflow_cdn(double crossflow_mach, double crossflow_reynolds) const;

  // Nose pressure (wave) axial-force coefficient at alpha = 0 (table built at construction).
  double nose_pressure_ca(double mach) const { return nose_ca_(mach); }
  // Local-cone value computed directly (Taylor-Maccoll at quadrature points), M >= M_att.
  double local_cone_ca(double mach) const;

  const AeroGeometry& geometry() const { return g_; }
  const AeroDerived& derived() const { return d_; }
  const Pchip& nose_pressure_table() const { return nose_ca_; }

 private:
  AeroGeometry g_;
  AeroOptions opt_;
  AeroDerived d_;
  Pchip profile_;  // r(x) of a tabulated nose
  Pchip eta_;      // eta(Mn) for this body's l/d
  Pchip nose_ca_;  // nose pressure CA0 vs Mach
  double ogive_radius_ = 0;  // tangent-ogive arc radius [m]
  double fin_area_ratio_ = 0;      // 2 A_f / S (two-panel wing alone over S)
  double fin_wet_ratio_ = 0;       // fin wetted area / S
  double fin_chord_ratio_ = 0;     // mean chord / L (Reynolds number scaling)
};

// ---------------------------------------------------------------------------------------
// Building blocks (exposed for the validation program)

// Kármán-Schoenherr incompressible turbulent mean skin friction, 0.242/sqrt(Cf) = log10(Re Cf).
double skin_friction_incompressible(double reynolds);
// T' method (TN 3391 eq. 2 + C1-C3), adiabatic wall, recovery factor 0.89, gamma 1.4,
// Sutherland constant 110.4 K. Reference Reynolds number below 1e3 is clamped to 1e3.
double skin_friction_compressible(double reynolds, double mach, double static_temperature_K);
// Sutherland (US Standard Atmosphere 1976): mu = 1.458e-6 T^1.5 / (T + 110.4).
double sutherland_viscosity(double temperature_K);
double reynolds_number(double density, double speed, double length, double temperature_K);

double crossflow_drag_coefficient(double crossflow_mach);  // Cdn, figure 1 table, PCHIP
// Reynolds-dependent Cdn (MODEL.md 7.2): figure-1 value times
// [1 - w(Mn) (1 - r(Re_n))], r = figure-2 band centre / figure-2 subcritical plateau,
// w = 1 for Mn <= fade_start falling smoothly to 0 at Mn = fade_end (default 0.4 -> 0.6).
double crossflow_drag_coefficient(double crossflow_mach, double crossflow_reynolds,
                                  double fade_start_mn = kReynoldsFadeStartMn,
                                  double fade_end_mn = kReynoldsFadeEndMn);
double crossflow_reynolds_ratio(double crossflow_reynolds);  // r(Re_n), figure 2
double crossflow_reynolds_ratio(double crossflow_reynolds, CrossflowBand band);
double crossflow_reynolds_weight(double crossflow_mach,      // w(Mn)
                                 double fade_start_mn = kReynoldsFadeStartMn,
                                 double fade_end_mn = kReynoldsFadeEndMn);
double eta_figure4(double length_over_diameter);           // circular cylinder, PCHIP
Pchip eta_curve(double length_over_diameter);              // eta(Mn) for this l/d (MODEL.md 7)
double base_suction(double mach);  // -P_B (engine off), MODEL.md section 4.2
double nose_pressure_ca_mach1(NoseShape shape, double fineness);  // Barrowman 4-42 / 4-43

// Fins (wing alone = two exposed panels joined; per wing-alone area)
double fin_lift_slope_subsonic(double mach, double aspect_ratio, double cos_midchord_sweep);
double fin_lift_slope_supersonic(double mach, double aspect_ratio, double taper);  // Chart 8
double interference_k_wb(double r_over_s);  // TR 1307 eq. 14
double interference_k_bw(double r_over_s);  // TR 1307 eq. 21
double smoothstep(double x);                // 3x^2 - 2x^3 on [0, 1], clamped

// ---------------------------------------------------------------------------------------
// Table input (MODEL.md section 5): CSV header `mach,alpha_deg,ca,cn,xcp_m`, complete
// Mach x alpha grid, rows sorted by Mach then alpha (both ascending). Bilinear
// interpolation, edge values outside the grid. Errors throw TableError with line number.
struct TableError : std::runtime_error {
  TableError(int line_number, const std::string& message);
  int line;
};

class AeroTable {
 public:
  static AeroTable read_csv(std::istream& in);
  static AeroTable read_csv_file(const std::string& path);
  AeroCoefficients evaluate(double mach_number, double alpha_rad) const;
  const std::vector<double>& mach() const { return mach_; }
  const std::vector<double>& alpha_deg() const { return alpha_deg_; }
  const AeroCoefficients& at(std::size_t i_mach, std::size_t j_alpha) const {
    return values_[i_mach * alpha_deg_.size() + j_alpha];
  }

 private:
  std::vector<double> mach_, alpha_deg_;
  std::vector<AeroCoefficients> values_;
};

// Writes the model on a grid in the table format (17 significant digits).
void write_table_csv(std::ostream& out, const AeroModel& model, const std::vector<double>& mach,
                     const std::vector<double>& alpha_deg, double reynolds_L, bool engine_on,
                     double static_temperature_K = kDefaultStaticTemperatureK);

}  // namespace fts::d2
