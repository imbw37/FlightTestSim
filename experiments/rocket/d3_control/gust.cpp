#include "gust.hpp"

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace fts::d3 {

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kEdge = 30.0;  // classical gust ramp length [m]
// Table 2-63, severe turbulence: V_m [m/s] by H_b [km].
constexpr std::array<double, 9> kTableKm = {1, 2, 4, 6, 8, 10, 12, 14, 16};
constexpr std::array<double, 9> kVm150 = {8.82, 8.67, 8.77, 10.06, 10.67, 10.06, 8.60, 6.07, 4.00};
constexpr std::array<double, 9> kVm300 = {11.30, 11.23, 11.53, 13.24, 14.03, 13.45, 11.80, 8.48, 5.60};
}  // namespace

double classical_amplitude(double hb) {
  if (hb > 1000.0) return 9.0;
  if (hb < 300.0) return 6.0;
  return 6.0 + 3.0 / 700.0 * (hb - 300.0);
}

double model1997_vm(double dm, double hb) {
  const std::array<double, 9>* row = nullptr;
  if (dm == 150.0) row = &kVm150;
  else if (dm == 300.0) row = &kVm300;
  else throw std::invalid_argument("1997 gust model: half width must be 150 or 300 m");
  const double km = hb / 1000.0;
  // outside the table (below 1 km, above 16 km): the end row [가정]; the scan stays inside
  if (km <= kTableKm.front()) return row->front();
  if (km >= kTableKm.back()) return row->back();
  std::size_t i = 0;
  while (km > kTableKm[i + 1]) ++i;
  const double f = (km - kTableKm[i]) / (kTableKm[i + 1] - kTableKm[i]);
  return (*row)[i] + f * ((*row)[i + 1] - (*row)[i]);
}

double GustSpec::amplitude() const {
  switch (model) {
    case rules::GustModel::Classical: return classical_amplitude(base_alt);
    case rules::GustModel::Model1997: return model1997_vm(length, base_alt);
    case rules::GustModel::TimeCosine: return peak;
    default: return 0.0;
  }
}

double GustSpec::top_alt() const {
  if (model == rules::GustModel::Classical) return base_alt + length;
  if (model == rules::GustModel::Model1997) return base_alt + 2.0 * length;
  return base_alt;
}

GustValue gust_value(const GustSpec& g, double h, double t) {
  GustValue v;
  switch (g.model) {
    case rules::GustModel::Classical: {
      const double a = classical_amplitude(g.base_alt), x = h - g.base_alt, lam = g.length;
      if (x < 0 || x > lam) return v;
      if (x <= kEdge) {
        v.w = 0.5 * a * (1 - std::cos(kPi * x / kEdge));
        v.dw_dh = 0.5 * a * std::sin(kPi * x / kEdge) * kPi / kEdge;
      } else if (x <= lam - kEdge) {
        v.w = a;
      } else {
        const double y = x - lam;
        v.w = 0.5 * a * (1 - std::cos(kPi * y / kEdge));
        v.dw_dh = 0.5 * a * std::sin(kPi * y / kEdge) * kPi / kEdge;
      }
      return v;
    }
    case rules::GustModel::Model1997: {
      const double vm = model1997_vm(g.length, g.base_alt), x = h - g.base_alt, dm = g.length;
      if (x < 0 || x > 2 * dm) return v;
      v.w = 0.5 * vm * (1 - std::cos(kPi * x / dm));
      v.dw_dh = 0.5 * vm * std::sin(kPi * x / dm) * kPi / dm;
      return v;
    }
    case rules::GustModel::TimeCosine: {
      if (!(g.duration > 0)) return v;
      const double x = (t - g.t0) / g.duration;
      if (x < 0 || x > 1) return v;
      v.w = 0.5 * g.peak * (1 - std::cos(2 * kPi * x));
      v.dw_dh = 0.5 * g.peak * std::sin(2 * kPi * x) * 2 * kPi / g.duration;
      return v;
    }
    default: return v;
  }
}

}  // namespace fts::d3
