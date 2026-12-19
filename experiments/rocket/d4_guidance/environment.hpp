#pragma once
// Force environment seen by the 3DOF planner and by the guidance's own predictions (SPEC 3.2,
// 6.2). The reference is the D3 World (EGM2008 36x36 + Sun + Moon, NRLMSISE-00), the same
// world the 6DOF flight uses. Two test environments exist for the verification tests:
//   - Ideal: inverse-square gravity, no atmosphere (V3, V4)
//   - Symmetric: point mass + J2 and an exponential atmosphere, both symmetric about the
//     equator, so that a flight from 35 S mirrors one from 35 N exactly (V7)
#include <memory>

#include "fts/atmosphere.hpp"
#include "world.hpp"

namespace fts::d4 {

using fts::Vec3;
using fts::d3::LocalFrame;

class Environment {
 public:
  virtual ~Environment() = default;
  virtual Vec3 gravity(double t, const Vec3& r) const = 0;
  // Atmosphere (density 0 above the model top / in vacuum environments).
  virtual AtmosphereState atmosphere(double t, const Vec3& r) const = 0;
  virtual double altitude(double t, const Vec3& r) const = 0;  // geodetic [m]
  virtual double earth_angle(double t) const = 0;
  virtual Vec3 site_position(double t, double height) const = 0;  // ECI
  virtual LocalFrame site_frame(double t) const = 0;              // geodetic up/east/north, ECI
  virtual bool has_atmosphere() const { return true; }
};

// The D3 world (reference).
class WorldEnvironment : public Environment {
 public:
  explicit WorldEnvironment(const fts::d3::World& w) : w_(&w) {}
  Vec3 gravity(double t, const Vec3& r) const override { return w_->gravity(t, r); }
  AtmosphereState atmosphere(double t, const Vec3& r) const override { return w_->atmosphere(t, r); }
  double altitude(double t, const Vec3& r) const override { return w_->geodetic(t, r).h; }
  double earth_angle(double t) const override { return w_->earth_angle(t); }
  Vec3 site_position(double t, double h) const override { return w_->site_position(t, h); }
  LocalFrame site_frame(double t) const override { return w_->site_frame(t); }
  const fts::d3::World& world() const { return *w_; }

 private:
  const fts::d3::World* w_;
};

// Simple analytic environment: gravity mu/r^2 (+ optional J2), optional exponential
// atmosphere rho0 exp(-h/H) at constant temperature, spherical Earth of radius R for the site
// and the altitude, rotation omega_E from angle 0 at t = 0.
struct AnalyticConfig {
  double j2 = 0;              // 0 = inverse square
  double re_gravity = 6378136.3;
  bool atmosphere = false;
  double rho0 = 1.225, scale_height = 7200.0, temperature = 250.0;
  double site_lat = 0, site_lon = 0;  // geocentric = geodetic (sphere) [rad]
  double radius = 6378137.0;
  bool rotating = true;
};
class AnalyticEnvironment : public Environment {
 public:
  explicit AnalyticEnvironment(const AnalyticConfig& c) : c_(c) {}
  Vec3 gravity(double t, const Vec3& r) const override;
  AtmosphereState atmosphere(double t, const Vec3& r) const override;
  double altitude(double t, const Vec3& r) const override;
  double earth_angle(double t) const override;
  Vec3 site_position(double t, double h) const override;
  LocalFrame site_frame(double t) const override;
  bool has_atmosphere() const override { return c_.atmosphere; }
  const AnalyticConfig& config() const { return c_; }

 private:
  AnalyticConfig c_;
};

// Point mass + J2 gravity (guidance prediction "N", SPEC 5.2).
Vec3 gravity_j2(const Vec3& r, double mu, double j2, double re);

}  // namespace fts::d4
