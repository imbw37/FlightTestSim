#include "mass_model.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

#include "quadrature.hpp"

namespace fts::d3 {

double ogive_radius(double x, double ln, double r) {
  const double rho = (r * r + ln * ln) / (2.0 * r);
  const double d = ln - x;
  return std::sqrt(std::max(0.0, rho * rho - d * d)) - (rho - r);
}

MassModel::MassModel(const VehicleSpec& v) : v_(v) {
  if (v_.n_stages() < 1 || v_.n_stages() > kMaxStages)
    throw std::invalid_argument("MassModel: 1..3 stages");
  if (v_.fairing_length > 0) {
    // Gauss-Legendre over 32 panels x 8 points; the ogive radius is smooth on [0, Ln].
    const double ln = v_.fairing_length, R = v_.radius();
    double vol = 0, m1 = 0, r4 = 0, sx2 = 0;
    const auto& gl = gauss_legendre_rule(8);
    const int panels = 32;
    for (int p = 0; p < panels; ++p) {
      const double a = ln * p / panels, b = ln * (p + 1) / panels;
      for (std::size_t i = 0; i < gl.x.size(); ++i) {
        const double x = 0.5 * (a + b) + 0.5 * (b - a) * gl.x[i];
        const double w = 0.5 * (b - a) * gl.w[i];
        const double r = ogive_radius(x, ln, R);
        const double S = std::numbers::pi * r * r;
        vol += w * S;
        m1 += w * S * x;
        r4 += w * std::numbers::pi * r * r * r * r / 2.0;
        sx2 += w * S * x * x;
      }
    }
    fair_v_ = vol;
    fair_xc_ = m1 / vol;
    fair_r4_ = r4;
    fair_sx2_ = sx2;
  }
}

double MassModel::tank_length(int k) const {
  return v_.stages[k].length - v_.stages[k].engine_section;
}

double MassModel::fill_height(int /*k*/, double m) const { return m / (v_.prop_density * v_.area()); }

double MassModel::pivot_station(const Configuration& c) const {
  return v_.stage_bottom(c.bottom) - v_.stages[c.bottom].engine_section - c.front_station(v_);
}

double MassModel::exit_station(const Configuration& c) const {
  return v_.stage_bottom(c.bottom) - c.front_station(v_);
}

std::vector<MassComponent> MassModel::components(const Configuration& c, const PropArray& prop) const {
  std::vector<MassComponent> out;
  const double R = v_.radius(), f0 = c.front_station(v_);
  if (v_.fairing_length > 0) {
    // Fairing structure and payload, each uniform in the ogive volume (SPEC 3). The payload
    // stays on the last stage when the fairing separates (same distribution [가정]).
    auto ogive_solid = [&](const char* name, double m) {
      const double dens = m / fair_v_;
      const double ix = dens * fair_r4_;
      // transverse about the tip axis point: int rho (S r^2/4 + S x^2) dx; r^2 S / 4 = pi r^4 / 4
      const double it_tip = dens * (0.5 * fair_r4_ + fair_sx2_);
      out.push_back({name, m, fair_xc_ - f0, ix, it_tip - m * fair_xc_ * fair_xc_});
    };
    if (c.fairing) ogive_solid("fairing", v_.fairing_mass);
    ogive_solid("payload", v_.payload_mass);
  }
  for (int k = v_.n_stages() - 1; k >= c.bottom; --k) {
    const StageSpec& st = v_.stages[k];
    const double top = v_.stage_top(k) - f0;
    const double L = st.length;
    out.push_back({"structure", st.dry_mass, top + 0.5 * L, st.dry_mass * R * R,
                   st.dry_mass * (R * R / 2.0 + L * L / 12.0)});
    const double m = prop[k];
    if (m > 0) {
      const double h = fill_height(k, m);
      const double tb = top + L - st.engine_section;
      out.push_back({"propellant", m, tb - 0.5 * h, m * R * R / 2.0, m * (R * R / 4.0 + h * h / 12.0)});
    }
  }
  return out;
}

MassProperties MassModel::properties(const Configuration& c, const PropArray& prop) const {
  double m0 = 0, m1 = 0, j = 0, ix = 0;
  for (const MassComponent& mc : components(c, prop)) {
    m0 += mc.mass;
    m1 += mc.mass * mc.s_c;
    j += mc.it_own + mc.mass * mc.s_c * mc.s_c;
    ix += mc.ix;
  }
  MassProperties p;
  p.mass = m0;
  p.s_cg = m1 / m0;
  p.ix = ix;
  p.it = j - m0 * p.s_cg * p.s_cg;
  const double R = v_.radius();
  const int k = c.bottom;
  const double h = fill_height(k, std::max(0.0, prop[k]));
  p.s_surface = pivot_station(c) - h;
  p.dix_dmp = R * R / 2.0;
  p.ds_cg_dmp = (p.s_surface - p.s_cg) / m0;
  p.dit_dmp = R * R / 4.0 + (p.s_surface - p.s_cg) * (p.s_surface - p.s_cg);
  return p;
}

}  // namespace fts::d3
