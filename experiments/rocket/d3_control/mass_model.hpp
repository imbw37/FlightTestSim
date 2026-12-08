#pragma once
// Mass model (SPEC section 3): stage structure = uniform thin cylindrical shell over the
// stage length, propellant = solid cylinder of radius D/2 filled from the tank bottom (the
// upper end of the engine section) to h = m_p / (rho S) (the level falls as it burns),
// fairing structure and payload = uniform solids of the tangent-ogive volume (the payload
// stays after the fairing separates). Axisymmetric: inertia
// about the CG is diag(Ix, It, It) in body axes.
#include <array>
#include <vector>

#include "vehicle.hpp"

namespace fts::d3 {

inline constexpr int kMaxStages = 3;
using PropArray = std::array<double, kMaxStages>;

struct MassProperties {
  double mass = 0;
  double s_cg = 0;  // CG station from the configuration's front end [m]
  double ix = 0;    // roll inertia about the CG [kg m^2]
  double it = 0;    // transverse inertia about the CG [kg m^2]
  // Derivatives with respect to the propellant mass of the bottom (burning) stage:
  // removing propellant removes a thin disc at the liquid surface.
  double dix_dmp = 0, dit_dmp = 0, ds_cg_dmp = 0;
  double s_surface = 0;  // liquid surface station of the bottom stage (config-relative)
};

struct MassComponent {  // for reports and the M1 hand check
  const char* name;
  double mass, s_c, ix, it_own;  // s_c config-relative
};

class MassModel {
 public:
  explicit MassModel(const VehicleSpec& v);

  MassProperties properties(const Configuration& c, const PropArray& prop) const;
  std::vector<MassComponent> components(const Configuration& c, const PropArray& prop) const;

  // Config-relative stations of the bottom stage's gimbal pivot (tank bottom, on the axis
  // [가정]) and nozzle exit centre (stage lower end).
  double pivot_station(const Configuration& c) const;
  double exit_station(const Configuration& c) const;
  // Liquid height for a propellant mass (stage k).
  double fill_height(int k, double prop_mass) const;
  double tank_length(int k) const;

  // Fairing + payload solid (tangent ogive, uniform density): volume, centroid from the tip,
  // integral of pi r^4 / 2 dx, integral of S x^2 dx (computed at construction).
  double fairing_volume() const { return fair_v_; }
  double fairing_centroid() const { return fair_xc_; }
  const VehicleSpec& vehicle() const { return v_; }

 private:
  VehicleSpec v_;
  double fair_v_ = 0, fair_xc_ = 0, fair_r4_ = 0, fair_sx2_ = 0;
};

// Tangent-ogive radius at x from the tip (nose length Ln, base radius R).
double ogive_radius(double x, double nose_length, double radius);

}  // namespace fts::d3
