#include "aero_dist.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "mass_model.hpp"
#include "quadrature.hpp"

namespace fts::d3 {

namespace {
constexpr double kPi = std::numbers::pi;
}

DistributedAero::DistributedAero(const fts::d2::AeroGeometry& g, const fts::d2::AeroOptions& options)
    : geom_(g), model_(g, options) {
  const double D = g.diameter, R = 0.5 * D, L = g.length, Ln = g.nose_length;
  if (g.fins) throw std::invalid_argument("DistributedAero: fins are not modelled (bodies only)");
  auto add_panel = [&](double a, double b, int n) {
    const GaussRule& gl = gauss_legendre_rule(n);
    for (int i = 0; i < n; ++i) {
      const double s = 0.5 * (a + b) + 0.5 * (b - a) * gl.x[i];
      nodes_.push_back({s, 0.5 * (b - a) * gl.w[i], 0.0, 0.0});
    }
  };
  using fts::d2::NoseShape;
  if (g.nose_shape == NoseShape::Tabulated) {
    std::vector<double> xs, rs;
    for (const auto& p : g.nose_profile) {
      xs.push_back(p.x);
      rs.push_back(p.r);
    }
    profile_ = fts::d2::Pchip(xs, rs);
    // r is a cubic per knot interval: 4 points integrate S and s S exactly.
    for (std::size_t i = 0; i + 1 < xs.size(); ++i) add_panel(xs[i], xs[i + 1], 4);
  } else if (g.nose_shape == NoseShape::Cone) {
    add_panel(0.0, Ln, 4);
  } else {
    // Tangent ogive: analytic radius, nearest singularity far outside [0, Ln].
    add_panel(0.0, 0.5 * Ln, 8);
    add_panel(0.5 * Ln, Ln, 8);
  }
  if (L > Ln) {
    const int panels = std::max(1, static_cast<int>(std::ceil((L - Ln) / (2.5 * D))));
    for (int p = 0; p < panels; ++p)
      add_panel(Ln + (L - Ln) * p / panels, Ln + (L - Ln) * (p + 1) / panels, 4);
  }
  double m1 = 0, a1 = 0;
  for (Node& n : nodes_) {
    n.r = radius_at(n.s);
    n.area = kPi * n.r * n.r;
    vol_ += n.w * n.area;
    m1 += n.w * n.area * n.s;
    vol2_ += n.w * n.area * n.s * n.s;
    ap_ += n.w * 2.0 * n.r;
    a1 += n.w * 2.0 * n.r * n.s;
  }
  x_vol_ = m1 / vol_;
  x_ap_ = a1 / ap_;
  base_area_ = kPi * R * R;
}

double DistributedAero::radius_at(double s) const {
  const double R = 0.5 * geom_.diameter, Ln = geom_.nose_length;
  if (s >= Ln) return R;
  if (s <= 0) return 0.0;
  using fts::d2::NoseShape;
  if (geom_.nose_shape == NoseShape::Tabulated) return profile_(s);
  if (geom_.nose_shape == NoseShape::Cone) return R * s / Ln;
  return ogive_radius(s, Ln, R);
}

DistributedAero::Normal DistributedAero::normal_terms(const FlowState& f, const Vec3& w, double q,
                                                      double mach, double re_L,
                                                      const AeroTerms& terms) const {
  Normal o;
  const Vec3& v = f.v_rel;
  const double vx = v.x, vx2 = vx * vx;
  const double dl = geom_.diameter / geom_.length;
  // potential: G = g(a) e = cos(a) cos(a/2) c / |u| (no singularity at c = 0)
  auto crossflow = [&](double s, double& cy, double& cz) {
    const double rx = f.s_cg - s;
    cy = -(v.y + w.z * rx);
    cz = -(v.z - w.y * rx);
  };
  if (terms.potential) {
    double sgy = 0, sgz = 0;
    for (const Node& n : nodes_) {
      double cy, cz;
      crossflow(n.s, cy, cz);
      const double uu = std::sqrt(vx2 + cy * cy + cz * cz);
      if (uu <= 0) continue;
      const double ca = vx / uu;
      const double k = ca * std::sqrt(0.5 * (1.0 + ca)) / uu;
      sgy += n.w * n.area * k * cy;
      sgz += n.w * n.area * k * cz;
    }
    double cy, cz;
    crossflow(geom_.length, cy, cz);
    const double uu = std::sqrt(vx2 + cy * cy + cz * cz);
    double gy = 0, gz = 0;
    if (uu > 0) {
      const double ca = vx / uu;
      const double k = ca * std::sqrt(0.5 * (1.0 + ca)) / uu;
      gy = k * cy;
      gz = k * cz;
    }
    const double sb = base_area_;
    o.f_pot = Vec3{0.0, 2.0 * q * sb * gy, 2.0 * q * sb * gz};
    // M = 2q [ (s_cg - L) x^ x S_b G(L) + x^ x int S G ds ],  x^ x (0, a, b) = (0, -b, a)
    const double arm = f.s_cg - geom_.length;
    o.m_pot = Vec3{0.0, 2.0 * q * (-arm * sb * gz - sgz), 2.0 * q * (arm * sb * gy + sgy)};
  }
  if (terms.viscous) {
    double fy = 0, fz = 0, my = 0, mz = 0;
    for (const Node& n : nodes_) {
      double cy, cz;
      crossflow(n.s, cy, cz);
      const double cc2 = cy * cy + cz * cz;
      if (cc2 <= 0) continue;
      const double cc = std::sqrt(cc2), uu2 = vx2 + cc2;
      const double sa = cc / std::sqrt(uu2);
      const double mn = mach * sa;
      const double c = model_.eta(mn) * model_.crossflow_cdn(mn, re_L * dl * sa);
      // q eta Cdn 2 r sin^2(a) e = q eta Cdn 2 r |c| c / |u|^2
      const double k = n.w * q * c * 2.0 * n.r * cc / uu2;
      const double py = k * cy, pz = k * cz;
      const double rx = f.s_cg - n.s;
      fy += py;
      fz += pz;
      my += -rx * pz;
      mz += rx * py;
    }
    o.f_visc = Vec3{0.0, fy, fz};
    o.m_visc = Vec3{0.0, my, mz};
  }
  return o;
}

AeroLoads DistributedAero::loads(const FlowState& f, const AeroVariation& var,
                                 const AeroTerms& terms) const {
  AeroLoads out;
  const Vec3& v = f.v_rel;
  const double V = norm(v);
  if (!(V > 1e-9) || !(f.density > 0)) return out;
  const double S = reference_area();
  out.speed = V;
  out.mach = V / f.sound_speed;
  out.q_inf = 0.5 * f.density * V * V;
  out.reynolds_L = fts::d2::reynolds_number(f.density, V, geom_.length, f.temperature);
  out.alpha = std::atan2(std::sqrt(v.y * v.y + v.z * v.z), v.x);
  if (terms.axial) {
    const double ca = model_.evaluate(out.mach, out.alpha, out.reynolds_L, f.engine_on, f.temperature).ca;
    out.f_axial = Vec3{(v.x >= 0 ? -1.0 : 1.0) * ca * out.q_inf * S, 0.0, 0.0};
  }
  Normal nt;
  const double k = var.rotary_scale;
  if (k == 1.0) {
    nt = normal_terms(f, f.w_rel, out.q_inf, out.mach, out.reynolds_L, terms);
  } else {
    const Normal n0 = normal_terms(f, Vec3{0, 0, 0}, out.q_inf, out.mach, out.reynolds_L, terms);
    const Normal n1 = normal_terms(f, f.w_rel, out.q_inf, out.mach, out.reynolds_L, terms);
    nt.f_pot = n0.f_pot + k * (n1.f_pot - n0.f_pot);
    nt.m_pot = n0.m_pot + k * (n1.m_pot - n0.m_pot);
    nt.f_visc = n0.f_visc + k * (n1.f_visc - n0.f_visc);
    nt.m_visc = n0.m_visc + k * (n1.m_visc - n0.m_visc);
  }
  out.f_potential = var.potential_scale * nt.f_pot;
  out.m_potential = var.potential_scale * nt.m_pot;
  out.f_viscous = nt.f_visc;
  out.m_viscous = nt.m_visc;
  if (var.cp_shift_m != 0.0) {
    // lever arm (s_cg - (s + d)) = rho - d: extra moment (-d x^) x F = (0, d F_z, -d F_y)
    const double d = var.cp_shift_m;
    out.m_potential += Vec3{0.0, d * out.f_potential.z, -d * out.f_potential.y};
    out.m_viscous += Vec3{0.0, d * out.f_viscous.z, -d * out.f_viscous.y};
  }
  if (terms.added_mass) added_mass(f.density, f.s_cg, f.vdot_rel, var, &out.f_added_mass, &out.m_added_mass);
  out.force = out.f_axial + out.f_potential + out.f_viscous + out.f_added_mass;
  out.moment = out.m_potential + out.m_viscous + out.m_added_mass;
  return out;
}

}  // namespace fts::d3

namespace fts::d3 {
void DistributedAero::added_mass(double density, double s_cg, const Vec3& vdot, const AeroVariation& var,
                                 Vec3* force, Vec3* moment) const {
  // crossflow acceleration dw/dt = lateral part of -d(v_rel)/dt (body frame)
  const double ay = -vdot.y, az = -vdot.z;
  const double m = var.rotary_scale * density * vol_;
  *force = Vec3{0.0, m * ay, m * az};
  const double arm = s_cg - x_vol_;
  *moment = Vec3{0.0, -m * arm * az, m * arm * ay};
}
}  // namespace fts::d3
