// Lines and marks of the 3D view: the ascent path by stage, the stage separation points and
// the launch site (Earth-fixed, turning with the Earth), the current two-body orbit and the
// satellite (inertial), the ground track of the last 3 revolutions and the Sun's direction.
#include <algorithm>
#include <cmath>
#include <numbers>

#include "fts/sim/playback.hpp"
#include "render.hpp"
#include "rlgl.h"

namespace fts::app {

namespace {

constexpr int kEllipsePoints = 256;
constexpr int kTrackPerRev = 180;      // ground track samples per revolution
constexpr int kTrackRevs = 3;
constexpr double kTrackMaxPiece = 1.5 * c::DEG;  // great-circle pieces between samples
constexpr int kTrackMaxPieces = 32;
constexpr double kTrackLift = 15e3;    // m above the ellipsoid (no depth fight with the surface)
constexpr double kSiteMarkMinDist = 20e3;  // m

constexpr Color kOrbitColor{120, 230, 140, 255};
constexpr Color kSatelliteColor{255, 255, 255, 255};
constexpr Color kSeparationColor{255, 255, 255, 255};
constexpr Color kSiteColor{255, 225, 110, 255};
constexpr Color kSunColor{255, 214, 70, 255};

Color scaled(Color col, double k) {
  const auto ch = [k](unsigned char v) { return static_cast<unsigned char>(std::clamp(v * k, 0.0, 255.0)); };
  return {ch(col.r), ch(col.g), ch(col.b), col.a};
}

void vertex(const Vector3& v) { rlVertex3f(v.x, v.y, v.z); }

void line(const Pass& p, Vec3 a, Vec3 b, Color col) {
  if (!p.clip(a, b)) return;
  rlColor4ub(col.r, col.g, col.b, col.a);
  vertex(p.at(a));
  vertex(p.at(b));
}

void marker(const Pass& p, const Vec3& at, double px, Color col) {
  DrawSphereEx(p.at(at), p.px_size(at, px), 6, 10, col);
}

}  // namespace

Conic conic_of(const State6& s) {
  const double mu = c::GM_EARTH, r = norm(s.r);
  const Vec3 h = cross(s.r, s.v);
  const Vec3 e_vec = cross(s.v, h) / mu - s.r / r;
  Conic k;
  k.a = 1.0 / (2.0 / r - dot(s.v, s.v) / mu);
  k.e = norm(e_vec);
  k.p_hat = k.e > 1e-9 ? e_vec / k.e : s.r / r;  // circular: any in-plane axis
  k.q_hat = normalized(cross(h, k.p_hat));
  return k;
}

void draw_ascent_path(const Pass& p, const Frame& f) {
  const std::vector<sim::AscentSample>& samples = f.r.ascent;
  const std::vector<Vec3>& path = f.d.path_ecef;
  if (path.size() < 2 || path.size() != samples.size()) return;
  // Flown up to the vehicle in bright stage colours, the rest dim.
  const bool flown_all = f.t >= samples.back().t;
  const std::size_t now = sim::find_index(samples, f.t);
  rlBegin(RL_LINES);
  for (std::size_t i = 0; i + 1 < path.size(); ++i) {
    const Color bright = stage_color(samples[i].stage), dim = scaled(bright, 0.35);
    const Vec3 a = f.fixed(path[i]), b = f.fixed(path[i + 1]);
    if (flown_all || i < now) {
      line(p, a, b, bright);
    } else if (i == now && f.t >= samples[i].t) {
      line(p, a, f.pose.r, bright);
      line(p, f.pose.r, b, dim);
    } else {
      line(p, a, b, dim);
    }
  }
  rlEnd();
}

void draw_ascent_marks(const Pass& far_pass, const Frame& f) {
  for (const Vec3& s : f.d.separation_ecef) marker(far_pass, f.fixed(s), 4.0, kSeparationColor);
  // the launch site, unless the camera is next to it (the rocket stands there)
  const Vec3 site = f.fixed(f.d.site_ecef);
  if (!f.d.path_ecef.empty() && norm(site - far_pass.eye) > kSiteMarkMinDist) marker(far_pass, site, 3.5, kSiteColor);
}

void draw_orbit(const Pass& far_pass, const Frame& f) {
  const Conic k = conic_of(f.sat);
  if (k.elliptic()) {  // also one that meets the Earth: the Earth hides that part
    const double b = k.a * std::sqrt(1 - k.e * k.e);
    const auto point = [&](int i) {
      const double E = 2 * std::numbers::pi * i / kEllipsePoints;
      return k.a * (std::cos(E) - k.e) * k.p_hat + b * std::sin(E) * k.q_hat;
    };
    rlBegin(RL_LINES);
    Vec3 prev = point(0);
    for (int i = 1; i <= kEllipsePoints; ++i) {
      const Vec3 next = point(i);
      line(far_pass, prev, next, kOrbitColor);
      prev = next;
    }
    rlEnd();
  }
  marker(far_pass, f.sat.r, 5.0, kSatelliteColor);
}

void draw_ground_track(const Pass& far_pass, const Frame& f) {
  const Conic k = conic_of(f.sat);
  if (!k.elliptic() || f.r.orbit.snapshots.empty()) return;
  const double period = 2 * std::numbers::pi * std::sqrt(k.a * k.a * k.a / c::GM_EARTH);
  const double t0 = std::max(f.r.orbit.snapshots.front().t, f.t - kTrackRevs * period);
  const double span = f.t - t0;
  if (!(span > 0)) return;
  const int n = std::clamp(static_cast<int>(std::ceil(span / period * kTrackPerRev)) + 1, 2,
                           kTrackRevs * kTrackPerRev + 1);
  // Sub-satellite directions, Earth-fixed at their time, drawn where they are at t.
  const auto ground_dir = [&](double ti) {
    const State6 s = sim::orbit_state_at(f.r.orbit, ti);
    const double th = sim::earth_angle(f.r, ti);
    const Vec3 u{std::cos(th) * s.r.x + std::sin(th) * s.r.y, -std::sin(th) * s.r.x + std::cos(th) * s.r.y, s.r.z};
    return f.fixed(normalized(u));
  };
  const auto ground_point = [](const Vec3& dir) { return dir * (ellipsoid_radius(dir) + kTrackLift); };
  rlBegin(RL_LINES);
  Vec3 prev = ground_dir(t0);
  for (int i = 1; i < n; ++i) {
    const Vec3 next = ground_dir(t0 + span * i / (n - 1));
    const Color col = scaled({255, 170, 80, 255}, 0.3 + 0.7 * i / (n - 1));  // older: dimmer
    const double angle = std::acos(std::clamp(dot(prev, next), -1.0, 1.0));
    const int pieces = std::clamp(static_cast<int>(std::ceil(angle / kTrackMaxPiece)), 1, kTrackMaxPieces);
    Vec3 a = ground_point(prev);
    for (int j = 1; j <= pieces; ++j) {
      const double s = static_cast<double>(j) / pieces;
      const Vec3 b = ground_point(normalized((1 - s) * prev + s * next));
      line(far_pass, a, b, col);
      a = b;
    }
    prev = next;
  }
  rlEnd();
}

Vec3 draw_sun_arrow(const Pass& far_pass, const Frame& f) {
  const double r = c::WGS84_A;
  const Vec3 start = 1.04 * r * f.sun, neck = 1.65 * r * f.sun, tip = 1.9 * r * f.sun;
  const float shaft = static_cast<float>(0.02 * r / far_pass.unit), head = static_cast<float>(0.075 * r / far_pass.unit);
  DrawCylinderEx(far_pass.at(start), far_pass.at(neck), shaft, shaft, 8, kSunColor);
  DrawCylinderEx(far_pass.at(neck), far_pass.at(tip), head, 0.0f, 16, kSunColor);
  return tip;
}

}  // namespace fts::app
