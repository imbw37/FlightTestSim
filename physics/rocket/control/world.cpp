#include "world.hpp"

#include <cmath>

#include "fts/constants.hpp"
#include "fts/forces.hpp"

namespace fts::d3 {

namespace {
LocalFrame frame_ecef(double lat, double lon) {
  const double cl = std::cos(lat), sl = std::sin(lat), co = std::cos(lon), so = std::sin(lon);
  return {{cl * co, cl * so, sl}, {-so, co, 0.0}, {-sl * co, -sl * so, cl}};
}
LocalFrame to_eci(const LocalFrame& f, double theta) {
  return {ecef_to_eci(f.up, theta), ecef_to_eci(f.east, theta), ecef_to_eci(f.north, theta)};
}
}  // namespace

World::World(const WorldConfig& cfg)
    : cfg_(cfg),
      gravity_(GravityField::load_gfc(cfg.gravity_file, cfg.gravity_degree)),
      eph_(make_world_epoch({cfg.month, cfg.day, cfg.local_solar_hour, cfg.site.lon})),
      atm_(eph_, cfg.solar) {}

Vec3 World::earth_rate() { return {0.0, 0.0, c::OMEGA_EARTH}; }

Vec3 World::gravity(double t, const Vec3& r) const {
  const double th = eph_.earth_rotation_angle(t);
  Vec3 a = ecef_to_eci(gravity_.accel_ecef(eci_to_ecef(r, th), cfg_.gravity_degree), th);
  a += third_body_accel(r, eph_.sun_position(t), c::GM_SUN);
  a += third_body_accel(r, eph_.moon_position(t), c::GM_MOON);
  return a;
}

AtmosphereState World::atmosphere(double t, const Vec3& r) const { return atm_.at(t, r); }

Geodetic World::geodetic(double t, const Vec3& r) const {
  return ecef_to_geodetic(eci_to_ecef(r, eph_.earth_rotation_angle(t)));
}

LocalFrame World::local_frame(double t, const Vec3& r) const {
  const Geodetic g = geodetic(t, r);
  return to_eci(frame_ecef(g.lat, g.lon), eph_.earth_rotation_angle(t));
}

Vec3 World::site_position(double t, double height) const {
  const Geodetic g{cfg_.site.lat, cfg_.site.lon, cfg_.site.height + height};
  return ecef_to_eci(geodetic_to_ecef(g), eph_.earth_rotation_angle(t));
}

LocalFrame World::site_frame(double t) const {
  return to_eci(frame_ecef(cfg_.site.lat, cfg_.site.lon), eph_.earth_rotation_angle(t));
}

}  // namespace fts::d3
