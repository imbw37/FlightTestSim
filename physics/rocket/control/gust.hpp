#pragma once
// Discrete gusts of NASA/TM-2008-215633 (SPEC 7.3, REFERENCES 6.1) as functions of geodetic
// altitude H, starting at the base altitude H_b:
//   classical gust (eqs. 2.73, 2.74), thickness lambda:
//     W = A/2 (1 - cos(pi (H - H_b)/30))           H_b <= H <= H_b + 30 m
//     W = A                                         H_b + 30 m <= H <= H_b + lambda - 30 m
//     W = A/2 (1 - cos(pi (H - H_b - lambda)/30))   H_b + lambda - 30 m <= H <= H_b + lambda
//     A = 9 m/s (H_b > 1000 m), 6 m/s (H_b < 300 m), 6 + (3/700)(H_b - 300) in between
//   1997 model (eq. 2.77), half width d_m:
//     W = V_m/2 (1 - cos(pi (H - H_b)/d_m))         H_b <= H <= H_b + 2 d_m
//     V_m from table 2-63 (severe turbulence) at H_b, linear between the table altitudes.
// Plus the first-result gust (reported variant only): 1 - cos in time.
#include "rules.hpp"

namespace fts::d3 {

struct GustSpec {
  rules::GustModel model = rules::GustModel::None;
  double length = 0;       // classical: lambda; 1997 model: d_m [m]
  double base_alt = 0;     // H_b [m]
  double azimuth = 0;      // where it blows to, from the launch azimuth [rad]
  // time gust (variant): W = peak/2 (1 - cos(2 pi (t - t0)/T)), t0 <= t <= t0 + T
  double t0 = -1, duration = 0, peak = 0;
  bool active() const { return model != rules::GustModel::None; }
  bool altitude_based() const {
    return model == rules::GustModel::Classical || model == rules::GustModel::Model1997;
  }
  double amplitude() const;   // A or V_m [m/s] (peak for the time gust)
  double top_alt() const;     // H_b + lambda or H_b + 2 d_m
};

double classical_amplitude(double base_alt);              // A(H_b) [m/s]
double model1997_vm(double half_width, double base_alt);  // V_m (d_m 150 or 300 m) [m/s]

struct GustValue {
  double w = 0;      // magnitude [m/s]
  double dw_dh = 0;  // d W / d H [1/s] (altitude gusts) or d W / d t [m/s^2] (time gust)
};
// Altitude gusts: value at geodetic altitude h. Time gust: value at time t.
GustValue gust_value(const GustSpec& g, double h, double t);

}  // namespace fts::d3
