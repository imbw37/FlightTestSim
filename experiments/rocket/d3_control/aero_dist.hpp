#pragma once
// Distributed aerodynamics with rotation (SPEC section 4). Reuses the decision-0005 model
// (fts::d2::AeroModel) for CA, eta and Cdn; only the normal force is rewritten as a
// distribution along the body:
//   potential (slender body):  N'_pot(s)  = q 2 d/ds[S(s) G(s)],  G = g(alpha_l) e,
//                              g(a) = sin(2a) cos(a/2) / 2
//   viscous crossflow:         N'_visc(s) = q eta(Mn_l) Cdn(Mn_l, Re_n,l) 2 r(s) sin^2(alpha_l) e
//   added mass (alpha-dot):    N'_am(s)   = rho S(s) dw/dt
// with the local air velocity u(s) = -(v_rel + w_rel x rho(s)) and e the direction of its
// crossflow part. Without rotation and alpha-dot the totals equal AeroModel::evaluate().
//
// Body axes: x forward (towards the nose), y, z right-handed. Stations s from the nose tip
// of this configuration, rearward. Moments are about the CG at station s_cg.
#include <vector>

#include "aero_model.hpp"
#include "d3_math.hpp"

namespace fts::d3 {

// Plant-side variations of SPEC 8 (sensitivity cases).
struct AeroVariation {
  double potential_scale = 1.0;  // CNa +-20 %: scales the potential term
  double cp_shift_m = 0.0;       // action point of potential + viscous terms moved rearward [m]
  double rotary_scale = 1.0;     // aero rotary damping: 0 = off, 2 = doubled (w terms + added mass)
};

// Term switches (tests).
struct AeroTerms {
  bool potential = true, viscous = true, axial = true, added_mass = true;
};

struct FlowState {
  Vec3 v_rel;     // CG velocity relative to the air, body axes [m/s]
  Vec3 w_rel;     // body angular velocity relative to the air mass, body axes [rad/s]
  Vec3 vdot_rel;  // body-frame time derivative of v_rel [m/s^2] (added-mass term)
  double density = 0, sound_speed = 340, temperature = 288.15;
  double s_cg = 0;  // CG station [m]
  bool engine_on = false;
};

struct AeroLoads {
  Vec3 force, moment;  // body axes, moment about the CG
  Vec3 f_potential, f_viscous, f_axial, f_added_mass;
  Vec3 m_potential, m_viscous, m_added_mass;
  double speed = 0, mach = 0, alpha = 0, q_inf = 0, reynolds_L = 0;
};

class DistributedAero {
 public:
  DistributedAero(const fts::d2::AeroGeometry& g, const fts::d2::AeroOptions& options = {});

  AeroLoads loads(const FlowState& f, const AeroVariation& var = {},
                  const AeroTerms& terms = {}) const;
  // Added-mass term alone (SPEC 4.3): force rho V dw/dt, moment about the CG; dw/dt is the
  // lateral part of -vdot_rel. Scaled by var.rotary_scale.
  void added_mass(double density, double s_cg, const Vec3& vdot_rel, const AeroVariation& var,
                  Vec3* force, Vec3* moment) const;
  // int S (s - s_cg)^2 ds: rho times this is the added pitch inertia of the air (Sacks Cmq-dot
  // term, not modelled; reported as a ratio to It).
  double volume_inertia(double s_cg) const { return vol2_ - 2.0 * s_cg * vol_ * x_vol_ + s_cg * s_cg * vol_; }

  const fts::d2::AeroModel& model() const { return model_; }
  double length() const { return geom_.length; }
  double reference_area() const { return model_.derived().reference_area; }
  // Integrals from this model's quadrature (reports, A1)
  double volume() const { return vol_; }
  double volume_centroid() const { return x_vol_; }
  double planform_area() const { return ap_; }
  double planform_centroid() const { return x_ap_; }
  double radius_at(double s) const;
  std::size_t node_count() const { return nodes_.size(); }

 private:
  struct Node {
    double s, w, r, area;
  };
  struct Normal {
    Vec3 f_pot, m_pot, f_visc, m_visc;
  };
  Normal normal_terms(const FlowState& f, const Vec3& w_rel, double q_inf, double mach,
                      double re_L, const AeroTerms& terms) const;

  fts::d2::AeroGeometry geom_;
  fts::d2::AeroModel model_;
  fts::d2::Pchip profile_;  // tabulated nose only
  std::vector<Node> nodes_;
  double vol_ = 0, x_vol_ = 0, vol2_ = 0, ap_ = 0, x_ap_ = 0, base_area_ = 0;
};

}  // namespace fts::d3
