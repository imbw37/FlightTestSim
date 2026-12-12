// The rocket at real size in the near pass (metres, camera-relative): the attached stages as
// cylinders of the vehicle's diameter, the fairing as its tangent ogive and, after the
// fairing separation, the payload on the last stage. Placed by the mass model's centre of
// mass (the flight's position is the CG; at lift-off the nozzle exit stands on the pad),
// oriented by the attitude and lit by the Sun (ambient only in the Earth's shadow).
#include <algorithm>
#include <cmath>
#include <numbers>
#include <span>
#include <vector>

#include "render.hpp"
#include "rlgl.h"

namespace fts::app {

namespace {

constexpr int kSides = 24;
constexpr int kOgiveSegments = 14;
constexpr double kAmbient = 0.32, kDiffuse = 0.75;
constexpr double kPayloadRadius = 0.55;  // of the vehicle radius
constexpr double kPayloadStart = 0.45;   // of the fairing length from the nose
constexpr Color kBodyColor{226, 226, 222, 255};
constexpr Color kFairingColor{238, 238, 238, 255};
constexpr Color kPayloadColor{214, 172, 64, 255};
constexpr Color kBaseColor{140, 140, 150, 255};  // light enough to read as a closed end in shadow

struct ProfilePoint {
  double s, radius;  // station from the nose [m], radius [m]
};

Color mix(Color a, Color b, double k) {
  const auto ch = [k](unsigned char x, unsigned char y) { return static_cast<unsigned char>(x + (y - x) * k); };
  return {ch(a.r, b.r), ch(a.g, b.g), ch(a.b, b.b), 255};
}

// Surfaces of revolution about the body x axis, emitted camera-relative in metres.
class Lathe {
 public:
  Lathe(const Pass& near_pass, const Frame& f, double s_cg) : s_cg_(s_cg), sun_(f.sun) {
    base_ = f.pose.r - near_pass.eye;
    ax_ = d3::rotate(f.pose.q, {1, 0, 0});
    ay_ = d3::rotate(f.pose.q, {0, 1, 0});
    az_ = d3::rotate(f.pose.q, {0, 0, 1});
    // in the Earth's (cylindrical) shadow
    const double along = dot(f.pose.r, f.sun);
    lit_ = along > 0 || norm(f.pose.r - along * f.sun) > c::WGS84_A;
    for (int j = 0; j <= kSides; ++j) {
      const double phi = 2 * std::numbers::pi * j / kSides;
      radial_[j] = std::cos(phi) * ay_ + std::sin(phi) * az_;
    }
  }

  // The surface through the profile points (in station order).
  void surface(std::span<const ProfilePoint> pts, Color col) {
    rlBegin(RL_TRIANGLES);
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      const ProfilePoint &p0 = pts[i], &p1 = pts[i + 1];
      // outward normal in the (axial, radial) plane; the profile runs from the nose backwards
      const double na = p1.radius - p0.radius, nr = p1.s - p0.s, nn = std::hypot(na, nr);
      if (!(nn > 0)) continue;
      for (int j = 0; j < kSides; ++j) {
        emit(p0, j, na / nn, nr / nn, col);
        emit(p1, j, na / nn, nr / nn, col);
        emit(p1, j + 1, na / nn, nr / nn, col);
        emit(p0, j, na / nn, nr / nn, col);
        emit(p1, j + 1, na / nn, nr / nn, col);
        emit(p0, j + 1, na / nn, nr / nn, col);
      }
    }
    rlEnd();
  }

  // A flat end at station s, facing the nose (+x) or the tail. Wound counter-clockwise as
  // seen from the side it faces, like the surfaces: back faces are culled when the batch
  // is drawn.
  void disc(double s, double radius, bool facing_nose, Color col) {
    const double n = facing_nose ? 1.0 : -1.0;
    rlBegin(RL_TRIANGLES);
    for (int j = 0; j < kSides; ++j) {
      emit({s, 0}, j, n, 0, col);
      emit({s, radius}, facing_nose ? j : j + 1, n, 0, col);
      emit({s, radius}, facing_nose ? j + 1 : j, n, 0, col);
    }
    rlEnd();
  }

 private:
  void emit(const ProfilePoint& p, int j, double n_axial, double n_radial, Color col) {
    const Vec3 n = n_axial * ax_ + n_radial * radial_[j];
    const double k = std::min(1.0, kAmbient + (lit_ ? kDiffuse * std::max(0.0, dot(n, sun_)) : 0.0));
    rlColor4ub(static_cast<unsigned char>(col.r * k), static_cast<unsigned char>(col.g * k),
               static_cast<unsigned char>(col.b * k), 255);
    const Vec3 v = base_ + (s_cg_ - p.s) * ax_ + p.radius * radial_[j];
    rlVertex3f(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
  }

  double s_cg_;
  Vec3 sun_;
  Vec3 base_, ax_, ay_, az_;  // CG relative to the camera [m]; body axes in ECI
  bool lit_ = true;
  Vec3 radial_[kSides + 1];
};

int bottom_stage(const Frame& f) { return std::clamp(f.pose.stage, 0, f.d.mass->vehicle().n_stages() - 1); }

}  // namespace

double rocket_length(const Frame& f) {
  if (!f.d.mass) return 0;
  return f.d.mass->vehicle().stage_bottom(bottom_stage(f));  // from the nose (station 0)
}

void draw_rocket(const Pass& near_pass, const Frame& f) {
  if (!f.d.mass) return;
  const d3::MassModel& mass = *f.d.mass;
  const d3::VehicleSpec& v = mass.vehicle();
  const int n = v.n_stages(), bottom = bottom_stage(f);
  const bool fairing = v.fairing_length > 0 && f.t < f.d.t_fairing_sep;
  d3::PropArray prop{};
  for (int k = bottom; k < n; ++k) prop[k] = k == bottom ? f.pose.prop_kg : v.stages[k].prop_mass;
  const double s_cg = mass.properties({bottom, fairing}, prop).s_cg;

  const double radius = v.radius(), nose = v.fairing_length;
  Lathe lathe(near_pass, f, s_cg);
  if (fairing) {
    std::vector<ProfilePoint> ogive;
    for (int i = 0; i <= kOgiveSegments; ++i) {
      const double s = nose * i / kOgiveSegments;
      ogive.push_back({s, d3::ogive_radius(s, nose, radius)});
    }
    lathe.surface(ogive, kFairingColor);
  } else {
    const double r = kPayloadRadius * radius, top = kPayloadStart * nose;
    if (nose > 0) {
      const ProfilePoint payload[] = {{top, r}, {nose, r}};
      lathe.surface(payload, kPayloadColor);
      lathe.disc(top, r, true, kPayloadColor);
    }
    lathe.disc(v.stage_top(n - 1), radius, true, mix(kBodyColor, stage_color(n - 1), 0.3));
  }
  for (int k = n - 1; k >= bottom; --k) {
    const ProfilePoint stage[] = {{v.stage_top(k), radius}, {v.stage_bottom(k), radius}};
    lathe.surface(stage, mix(kBodyColor, stage_color(k), 0.3));
  }
  lathe.disc(v.stage_bottom(bottom), radius, false, kBaseColor);
}

}  // namespace fts::app
