#pragma once
// The "true environment" of the ascent, built from plan-1 fts_physics exactly as the orbit
// runner does (orbit_mission.cpp): WorldEpoch from make_world_epoch(), Ephemeris, Atmosphere
// (NRLMSISE-00 with SolarCycle), EGM2008 36x36 at the CG, Sun and Moon point masses with the
// indirect term. Ascent and orbit therefore share one world.
//
// THREAD SAFETY: NRLMSISE-00 is not thread-safe; use one World per process/thread and call
// atmosphere() from one thread only.
#include <filesystem>

#include "d3_math.hpp"
#include "fts/atmosphere.hpp"
#include "fts/ephemeris.hpp"
#include "fts/gravity.hpp"
#include "fts/time_frames.hpp"

namespace fts::d3 {

struct LaunchSite {
  double lat = 35.0 * 3.14159265358979323846 / 180.0;  // geodetic [rad]
  double lon = 0.0;                                      // [rad] [가정]
  double height = 0.0;                                   // pad (nozzle exit) height [m]
};

struct WorldConfig {
  LaunchSite site;
  int month = 3, day = 21;     // design-document default date (scenario default)
  double local_solar_hour = 12.0;
  SolarCycle solar;            // plan-1 defaults: F10.7 70-180, phase 0, Ap 15
  int gravity_degree = 36;
  std::filesystem::path gravity_file;  // EGM2008 .gfc
};

struct LocalFrame {  // ECI unit vectors at a point
  Vec3 up, east, north;
};

class World {
 public:
  explicit World(const WorldConfig& cfg);

  const WorldConfig& config() const { return cfg_; }
  const Ephemeris& ephemeris() const { return eph_; }
  double earth_angle(double t) const { return eph_.earth_rotation_angle(t); }
  static Vec3 earth_rate();  // (0, 0, omega_E) ECI

  // Gravity field (degree 36) + Sun + Moon, ECI acceleration at the CG.
  Vec3 gravity(double t, const Vec3& r_eci) const;
  AtmosphereState atmosphere(double t, const Vec3& r_eci) const;
  Geodetic geodetic(double t, const Vec3& r_eci) const;
  LocalFrame local_frame(double t, const Vec3& r_eci) const;  // geodetic up, east, north

  // Launch site position (ECI) at time t for a point `height` above the pad.
  Vec3 site_position(double t, double height) const;
  LocalFrame site_frame(double t) const;

 private:
  WorldConfig cfg_;
  GravityField gravity_;
  Ephemeris eph_;
  Atmosphere atm_;
};

}  // namespace fts::d3
