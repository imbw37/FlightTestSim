#pragma once
// Internal to the 3D view (scene.cpp, render_*.cpp): a drawing pass in camera-relative
// coordinates (overall design 7.4), the frame being drawn, and the drawing of its parts.
// raylib.h defines PI (and DEG2RAD) as macros: use std::numbers::pi here, not c::PI.
#include <cmath>
#include <limits>

#include "fts/constants.hpp"
#include "raylib.h"
#include "scene.hpp"

namespace fts::app {

inline constexpr double kFarUnit = 1e6;  // far pass: 1 drawing unit = 1,000 km
inline constexpr double kNearUnit = 1.0;  // near pass: metres
inline constexpr double kEarthB = c::WGS84_A * (1 - c::WGS84_F);  // polar radius [m]

// Radius of the WGS84 ellipsoid along a unit direction [m].
inline double ellipsoid_radius(const Vec3& u) {
  return 1.0 / std::sqrt((u.x * u.x + u.y * u.y) / (c::WGS84_A * c::WGS84_A) + u.z * u.z / (kEarthB * kEarthB));
}

// One pass: world positions (ECI, double) minus the camera position, in the pass's unit,
// converted to float only then. Lines are clipped here to the pass's depth range: the
// projection's depth remap (scene.cpp, projection()) loses the near pass's far plane and
// moves the far pass's near plane, so GL alone would let them cross into the other pass.
struct Pass {
  Vec3 eye;                 // camera position, ECI [m]
  double unit = kFarUnit;   // metres per drawing unit
  double px_per_tan = 1;    // pixels per unit tangent from the view axis (h / 2 / tan(fovy / 2))
  Vec3 forward{0, 0, 1};    // unit view direction (ECI)
  double depth_lo = 0;      // depth range along `forward` kept by clip() [m]
  double depth_hi = std::numeric_limits<double>::infinity();

  Vector3 at(const Vec3& p) const {
    const Vec3 d = (p - eye) / unit;
    return {static_cast<float>(d.x), static_cast<float>(d.y), static_cast<float>(d.z)};
  }
  // Drawing size of `px` pixels at p (markers that keep their size on screen).
  float px_size(const Vec3& p, double px) const {
    return static_cast<float>(norm(p - eye) / unit * px / px_per_tan);
  }
  // Trims the segment a-b (ECI [m]) to depth_lo <= depth <= depth_hi; false when nothing is left.
  bool clip(Vec3& a, Vec3& b) const {
    const double da = dot(a - eye, forward), db = dot(b - eye, forward);
    if ((da < depth_lo && db < depth_lo) || (da > depth_hi && db > depth_hi)) return false;
    const Vec3 a0 = a, b0 = b;
    const auto at_depth = [&](double d) { return a0 + (d - da) / (db - da) * (b0 - a0); };  // da != db here
    if (da < depth_lo) a = at_depth(depth_lo);
    else if (da > depth_hi) a = at_depth(depth_hi);
    if (db < depth_lo) b = at_depth(depth_lo);
    else if (db > depth_hi) b = at_depth(depth_hi);
    return true;
  }
};

// The frame being drawn, at world time t.
struct Frame {
  const sim::MissionResult& r;
  const SceneData& d;
  double t = 0;
  sim::Phase phase = sim::Phase::Ascent;
  double theta = 0, cos_theta = 1, sin_theta = 0;  // Earth rotation angle at t
  Vec3 sun{1, 0, 0};       // unit vector to the Sun (ECI)
  sim::AscentPose pose{};  // the vehicle at min(t, t_sep)
  State6 sat{};            // the satellite (orbit phase; the vehicle in the ascent)

  // An Earth-fixed point (or direction) where it is at t (ECI).
  Vec3 fixed(const Vec3& ecef) const {
    return {cos_theta * ecef.x - sin_theta * ecef.y, sin_theta * ecef.x + cos_theta * ecef.y, ecef.z};
  }
};

// Path colour of a stage (0 = stage 1); the rocket's stages use the same hues.
inline Color stage_color(int stage) {
  static constexpr Color kColors[] = {{255, 150, 60, 255}, {80, 200, 255, 255}, {200, 130, 255, 255}};
  return kColors[stage < 0 ? 0 : stage % 3];
}

// render_earth.cpp: the ellipsoid, ray-cast per pixel with the grid and the day/night side
// (shaders/earth.vs, earth.fs). Uses the projection and view loaded for the far pass.
void draw_earth(const Pass& far_pass, const Frame& f);
void unload_earth();

// render_paths.cpp
// The two-body conic of a state.
struct Conic {
  double a = 0, e = 0;  // semi-major axis [m] (< 0: unbound), eccentricity
  Vec3 p_hat, q_hat;    // perifocal axes: to the periapsis, 90 deg ahead in the orbit plane
  bool elliptic() const { return a > 0 && e < 1; }
  double apoapsis() const { return a * (1 + e); }
};
Conic conic_of(const State6& s);
// The ascent path (flown: stage colours; still to fly: dim), the stage separation points and
// the launch site. Earth-fixed: it turns with the Earth. In both passes.
void draw_ascent_path(const Pass& p, const Frame& f);
void draw_ascent_marks(const Pass& far_pass, const Frame& f);
// Orbit phase: the current two-body orbit and the satellite.
void draw_orbit(const Pass& far_pass, const Frame& f);
// Orbit phase: the ground track of the last 3 revolutions (bounded point count).
void draw_ground_track(const Pass& far_pass, const Frame& f);
// The direction of the Sun from the Earth's centre; returns the arrow's tip (ECI [m]).
Vec3 draw_sun_arrow(const Pass& far_pass, const Frame& f);

// render_rocket.cpp: the rocket at real size (near pass), the attached stages, the fairing or
// the payload, lit by the Sun.
void draw_rocket(const Pass& near_pass, const Frame& f);
// Length of the attached stack at t [m] (the near pass's depth range, the follow distance).
double rocket_length(const Frame& f);

}  // namespace fts::app
