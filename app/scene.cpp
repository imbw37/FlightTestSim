// The 3D view: the cameras, the two passes with their clip planes and parts of the depth
// buffer, mouse input and the Sun's label.
//
// Depth: rlgl has no depth-only clear, so the passes split the window depth range instead:
// the projection maps the near pass to [0, 0.02] and the far pass to [0.02, 1], so that the
// near pass lies in front of the far one. Unlike glDepthRange (applied after clipping), this
// remap of clip z also changes the clip test (projection()): the near pass keeps its near
// plane but has no far plane, and the far pass keeps its far plane but clips about 2 % nearer
// than its near plane, into the near pass's slice. So lines are clipped on the CPU to their
// pass's depth range (Pass::clip): the near pass draws nothing beyond its far plane (which
// would otherwise land on top of the Earth), the far pass no line nearer than its near plane.
// The other far-pass objects stay beyond it (the Earth and the satellite at least twice as
// far). The near pass is drawn only while its rocket is visible (in front of the camera, not
// behind the Earth, at least half a pixel long). Clip planes from the camera's distances:
// far, half the camera's height above the ellipsoid (and half the satellite's distance) to
// beyond the Earth and the orbit; near, tight around the rocket out to at least the far
// pass's near plane (nearer than half the camera's height, nothing is behind the Earth).
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>

#include "fts/constants.hpp"  // before raylib.h, which defines PI as a macro
#include "fts/time_frames.hpp"
#include "imgui.h"
#include "raylib.h"
#include "raymath.h"  // after raylib.h
#include "render.hpp"
#include "rlgl.h"

namespace fts::app {

namespace {

constexpr double kFovyDeg = 45.0;
constexpr double kNearDepthShare = 0.02;  // window depth [0, 0.02]: near pass; the rest: far pass
constexpr double kMinEyeAltitude = 2.0;   // m: the camera stays above the ground
constexpr double kPitchLimit = 85 * c::DEG;
constexpr double kDragRadPerPx = 0.005;
constexpr double kZoomPerNotch = 0.15;     // of log(distance) per wheel notch
constexpr double kOrbitFollowDist = 2.5e6;  // m
constexpr double kEarthViewDist = 4.0 * c::WGS84_A;
constexpr double kSiteOrbitDist = 3e6;      // m
constexpr Color kSpace{6, 8, 14, 255};
const Vec3 kEarthRate{0, 0, c::OMEGA_EARTH};

struct CameraPose {
  Vec3 eye, target, up;
};

int mode_index(SceneCamera m) { return static_cast<int>(m); }

double full_length(const SceneData& d) { return d.mass ? d.mass->vehicle().full_length() : 30.0; }
// The stack attached at the frame's time (shorter after each separation).
double attached_length(const Frame& f) {
  const double l = rocket_length(f);
  return l > 0 ? l : full_length(f.d);
}

Frame make_frame(const sim::MissionResult& r, const SceneData& d, double t) {
  const sim::Timeline tl = sim::make_timeline(r);
  Frame f{r, d};
  f.t = t;
  f.phase = sim::phase_at(tl, t);
  f.theta = sim::earth_angle(r, t);
  f.cos_theta = std::cos(f.theta);
  f.sin_theta = std::sin(f.theta);
  f.sun = sim::sun_dir_at(r, t);
  f.pose = sim::ascent_pose_at(r.ascent, std::min(t, tl.t_sep));
  f.sat = f.phase == sim::Phase::Orbit ? sim::orbit_state_at(r.orbit, t) : State6{f.pose.r, f.pose.v};
  return f;
}

// Unit horizontal part of w where `up` is vertical; `fallback` when it is (nearly) vertical.
Vec3 horizontal(const Vec3& w, const Vec3& up, const Vec3& fallback) {
  const Vec3 h = w - dot(w, up) * up;
  return norm(h) > 1e-9 * (1 + norm(w)) ? normalized(h) : fallback;
}

// Geodetic vertical at a point (the ellipsoid's normal direction).
Vec3 vertical(const Vec3& p) {
  return normalized({p.x / (c::WGS84_A * c::WGS84_A), p.y / (c::WGS84_A * c::WGS84_A), p.z / (kEarthB * kEarthB)});
}

double altitude(const Vec3& p) {
  const double r = norm(p);
  return r - ellipsoid_radius(p / r);
}

Vec3 above_ground(const Vec3& eye) {
  const double r = norm(eye);
  const Vec3 u = eye / r;
  const double lowest = ellipsoid_radius(u) + kMinEyeAltitude;
  return r < lowest ? u * lowest : eye;
}

Vec3 vehicle(const Frame& f) { return f.phase == sim::Phase::Orbit ? f.sat.r : f.pose.r; }

CameraPose camera_pose(const SceneView& v, const Frame& f) {
  const ViewControl& vc = v.control[mode_index(v.mode)];
  const double cp = std::cos(vc.pitch), sp = std::sin(vc.pitch), cy = std::cos(vc.yaw), sy = std::sin(vc.yaw);
  CameraPose cam;
  switch (v.mode) {
    case SceneCamera::Follow: {
      // Behind the vehicle (yaw 0) in its local horizontal frame: along the velocity relative
      // to the ground in the ascent (the launch direction while it is still slow), the inertial
      // velocity in orbit.
      const bool orbit = f.phase == sim::Phase::Orbit;
      cam.target = vehicle(f);
      cam.up = normalized(cam.target);
      const Vec3 downrange = f.fixed(f.d.downrange_ecef);
      const Vec3 w = orbit ? f.sat.v : f.pose.v - cross(kEarthRate, f.pose.r) + 5.0 * downrange;
      const Vec3 forward = horizontal(w, cam.up, horizontal(downrange, cam.up, {0, 0, 1}));
      const Vec3 right = cross(forward, cam.up);
      cam.eye = cam.target + vc.dist * (cp * (-cy * forward + sy * right) + sp * cam.up);
      break;
    }
    case SceneCamera::Earth:
      cam.target = {0, 0, 0};
      cam.up = {0, 0, 1};
      cam.eye = vc.dist * Vec3{cp * cy, cp * sy, sp};
      break;
    case SceneCamera::Site: {
      // Off the pad, turning with the Earth (yaw 0: downrange). The ascent: standing near the
      // pad, looking at the rocket. The orbit: above the launch site, looking at it (the ground
      // track and the satellite pass by; the satellite itself is mostly below the horizon).
      const Vec3 pad = f.fixed(f.d.site_ecef);
      cam.up = vertical(pad);
      const Vec3 downrange = horizontal(f.fixed(f.d.downrange_ecef), cam.up, {0, 0, 1});
      const Vec3 side = cross(downrange, cam.up);
      cam.eye = pad + vc.dist * (cp * (cy * downrange + sy * side) + sp * cam.up);
      cam.target = f.phase == sim::Phase::Orbit ? pad : vehicle(f);
      break;
    }
  }
  cam.eye = above_ground(cam.eye);
  return cam;
}

struct Limits {
  double dist_lo, dist_hi;  // m
};

Limits limits(SceneCamera m, const Frame& f) {
  switch (m) {
    case SceneCamera::Follow:
      return f.phase == sim::Phase::Orbit ? Limits{2e4, 2e8} : Limits{0.6 * attached_length(f), 5e6};
    case SceneCamera::Earth:
      return {1.2 * c::WGS84_A, 1e9};
    case SceneCamera::Site:
      break;
  }
  return {50, 2e7};
}

double default_dist(SceneCamera m, const Frame& f) {
  switch (m) {
    case SceneCamera::Follow:
      return f.phase == sim::Phase::Orbit ? kOrbitFollowDist : 3.0 * attached_length(f);
    case SceneCamera::Earth: {
      const Conic k = conic_of(f.sat);
      if (f.phase == sim::Phase::Orbit && k.elliptic()) return std::max(kEarthViewDist, 2.7 * std::min(k.apoapsis(), 3e8));
      return kEarthViewDist;
    }
    case SceneCamera::Site:
      break;
  }
  return f.phase == sim::Phase::Orbit ? kSiteOrbitDist : 12.0 * full_length(f.d);
}

// Perspective projection into the window depth range [d0, d1]: z_clip' = k z_clip + m w_clip
// maps NDC z from [-1, 1] to [2 d0 - 1, 2 d1 - 1]. GL clips z' (not z) to [-w, w]: with
// d0 = 0 the far plane is lost (z' <= w for every point ahead), with d1 = 1 the near plane
// moves to where z_ndc = -(d0 + d1) / (d1 - d0); see the header comment.
Matrix projection(double aspect, double z_near, double z_far, double d0, double d1) {
  const double f = 1.0 / std::tan(0.5 * kFovyDeg * c::DEG);
  const double a = -(z_far + z_near) / (z_far - z_near), b = -2.0 * z_far * z_near / (z_far - z_near);
  const double k = d1 - d0, m = d0 + d1 - 1;
  Matrix p{};
  p.m0 = static_cast<float>(f / aspect);
  p.m5 = static_cast<float>(f);
  p.m10 = static_cast<float>(k * a - m);
  p.m14 = static_cast<float>(k * b);
  p.m11 = -1.0f;
  return p;
}

Vector3 to_float(const Vec3& v) { return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

// View rotation of a camera at the drawing origin (positions are camera-relative).
Matrix look_at(const CameraPose& cam) {
  const Vec3 forward = normalized(cam.target - cam.eye);
  Vec3 up = cam.up;
  if (std::fabs(dot(forward, up)) > 0.999) up = std::fabs(forward.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
  return MatrixLookAt({0, 0, 0}, to_float(forward), to_float(up));
}

void load_projection(const Matrix& p) {
  rlDrawRenderBatchActive();  // the batch so far is drawn with the previous projection
  rlMatrixMode(RL_PROJECTION);
  rlLoadIdentity();
  rlMultMatrixf(MatrixToFloat(p));
  rlMatrixMode(RL_MODELVIEW);
}

// True when the segment a-b passes through the Earth (the ellipsoid 100 m smaller).
bool earth_blocks(const Vec3& a, const Vec3& b) {
  const double zs = c::WGS84_A / kEarthB;
  const Vec3 p{a.x, a.y, a.z * zs}, q{b.x, b.y, b.z * zs}, d = q - p;
  const double dd = dot(d, d);
  const double s = dd > 0 ? std::clamp(-dot(p, d) / dd, 0.0, 1.0) : 0.0;
  return norm(p + s * d) < c::WGS84_A - 100.0;
}

// Screen position [px] of a drawing-space point, nullopt behind the camera.
std::optional<ImVec2> to_screen(const Matrix& proj, const Matrix& view, const Vector3& p, const ViewRect& rect) {
  const Vector3 e = Vector3Transform(p, view);
  const float w = -e.z;
  if (!(w > 0)) return std::nullopt;
  const float x = proj.m0 * e.x / w, y = proj.m5 * e.y / w;
  return ImVec2{rect.x + 0.5f * (x + 1) * rect.w, rect.y + 0.5f * (1 - y) * rect.h};
}

// "태양" just beyond the arrow's tip, on the side away from the Earth's centre.
void sun_label(const Matrix& proj, const Matrix& view, const Pass& far_pass, const Vec3& tip, const ViewRect& rect) {
  const std::optional<ImVec2> at = to_screen(proj, view, far_pass.at(tip), rect);
  const std::optional<ImVec2> centre = to_screen(proj, view, far_pass.at({0, 0, 0}), rect);
  if (!at || !centre) return;
  const char* text = "태양";
  const ImVec2 size = ImGui::CalcTextSize(text);
  float dx = at->x - centre->x, dy = at->y - centre->y;
  const float len = std::hypot(dx, dy);
  if (len > 0) {
    dx /= len;
    dy /= len;
  }
  const float gap = 0.5f * ImGui::GetFontSize();
  const ImVec2 pos{at->x + dx * gap - (dx < 0 ? size.x : 0), at->y + dy * gap - (dy < 0 ? size.y : 0)};
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  dl->PushClipRect({rect.x, rect.y}, {rect.x + rect.w, rect.y + rect.h});
  dl->AddText(pos, IM_COL32(255, 214, 70, 255), text);
  dl->PopClipRect();
}

}  // namespace

SceneData make_scene_data(const sim::MissionResult& r, const sim::MissionInputs& in) {
  SceneData d;
  d3::VehicleSpec v = in.rocket == sim::RocketId::A ? d3::rocket_a() : d3::rocket_b();
  v.payload_mass = in.payload_kg;  // as the mission's flight configuration (d4::example_vehicle)
  d.mass.emplace(v);
  d.t_fairing_sep = std::numeric_limits<double>::infinity();
  for (const sim::MissionEvent& e : r.events)
    if (e.label_ko == "페어링 분리") d.t_fairing_sep = e.t;
  d.path_ecef.reserve(r.ascent.size());
  for (const sim::AscentSample& a : r.ascent) d.path_ecef.push_back(eci_to_ecef(a.r, sim::earth_angle(r, a.t)));
  if (!d.path_ecef.empty()) {
    const Geodetic g = ecef_to_geodetic(d.path_ecef.front());
    d.site_ecef = geodetic_to_ecef({g.lat, g.lon, 0});
    const Vec3 up = vertical(d.site_ecef);
    const Vec3 east = normalized(cross({0, 0, 1}, up));
    d.downrange_ecef = horizontal(d.path_ecef.back() - d.site_ecef, up, east);
  }
  for (const sim::TimeMark& m : sim::time_marks(r))
    if (m.kind == sim::MarkKind::StageSeparation)
      d.separation_ecef.push_back(eci_to_ecef(sim::ascent_pose_at(r.ascent, m.t).r, sim::earth_angle(r, m.t)));
  return d;
}

void reset_camera(SceneView& v, SceneCamera m, const sim::MissionResult& r, const SceneData& d, double t) {
  const Frame f = make_frame(r, d, t);
  ViewControl& vc = v.control[mode_index(m)];
  vc.dist = default_dist(m, f);
  switch (m) {
    case SceneCamera::Follow:
      vc.yaw = 0.5;
      vc.pitch = 0.25;
      break;
    case SceneCamera::Earth: {
      // Ascent: over the vehicle. Orbit: between the satellite and a side 63 deg from the Sun,
      // so that the satellite, the day side and the night side are all in view.
      Vec3 dir = normalized(f.pose.r);
      if (f.phase == sim::Phase::Orbit) {
        const double az = std::atan2(f.sun.y, f.sun.x) + 1.1, el = 25 * c::DEG;
        const Vec3 side{std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
        const Vec3 blend = normalized(f.sat.r) + side;
        dir = norm(blend) > 1e-6 ? normalized(blend) : side;
      }
      vc.yaw = std::atan2(dir.y, dir.x);
      vc.pitch = std::clamp(std::asin(std::clamp(dir.z, -1.0, 1.0)), -60 * c::DEG, 60 * c::DEG);
      break;
    }
    case SceneCamera::Site:
      vc.yaw = std::numbers::pi / 2;  // to the side of the flight
      vc.pitch = f.phase == sim::Phase::Orbit ? 50 * c::DEG : 0.12;
      break;
  }
}

void handle_camera_input(SceneView& v, const ViewRect& rect) {
  const Vector2 mouse = GetMousePosition();
  const bool inside =
      mouse.x >= rect.x && mouse.x < rect.x + rect.w && mouse.y >= rect.y && mouse.y < rect.y + rect.h;
  const bool usable = inside && !ImGui::GetIO().WantCaptureMouse;
  if (usable && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) v.dragging = true;
  if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) v.dragging = false;
  ViewControl& vc = v.control[mode_index(v.mode)];
  if (v.dragging) {
    const Vector2 d = GetMouseDelta();
    vc.yaw -= d.x * kDragRadPerPx;
    vc.pitch = std::clamp(vc.pitch + d.y * kDragRadPerPx, -kPitchLimit, kPitchLimit);
  }
  const float wheel = usable ? GetMouseWheelMove() : 0.0f;
  if (wheel != 0) vc.dist *= std::exp(-kZoomPerNotch * wheel);  // clamped when drawn (by phase)
}

void draw_scene(SceneView& v, const SceneData& d, const sim::MissionResult& r, double t, const ViewRect& rect) {
  if (!(rect.w >= 1 && rect.h >= 1) || (r.ascent.empty() && r.orbit.snapshots.empty())) return;
  const Frame f = make_frame(r, d, t);
  if (f.phase != v.phase) {  // metres from the rocket, thousands of km from the satellite
    v.phase = f.phase;
    v.control[mode_index(SceneCamera::Follow)].dist = default_dist(SceneCamera::Follow, f);
    v.control[mode_index(SceneCamera::Earth)].dist = default_dist(SceneCamera::Earth, f);
    if (!r.ascent.empty()) reset_camera(v, SceneCamera::Site, r, d, t);  // looks at something else (no site without an ascent)
  }
  ViewControl& vc = v.control[mode_index(v.mode)];
  const Limits lim = limits(v.mode, f);
  vc.dist = std::clamp(vc.dist, lim.dist_lo, lim.dist_hi);
  const CameraPose cam = camera_pose(v, f);

  DrawRectangle(static_cast<int>(rect.x), static_cast<int>(rect.y), static_cast<int>(std::ceil(rect.w)),
                static_cast<int>(std::ceil(rect.h)), kSpace);
  // the 3D region in framebuffer pixels (GL: from the bottom)
  const float sx = static_cast<float>(GetRenderWidth()) / static_cast<float>(GetScreenWidth());
  const float sy = static_cast<float>(GetRenderHeight()) / static_cast<float>(GetScreenHeight());
  const int vx = static_cast<int>(std::lround(rect.x * sx)), vw = static_cast<int>(std::lround(rect.w * sx));
  const int vy = static_cast<int>(std::lround(rect.y * sy)), vh = static_cast<int>(std::lround(rect.h * sy));
  if (vw < 1 || vh < 1) return;
  rlDrawRenderBatchActive();
  rlViewport(vx, GetRenderHeight() - (vy + vh), vw, vh);

  const double aspect = static_cast<double>(rect.w) / rect.h;
  const double px_per_tan = 0.5 * rect.h / std::tan(0.5 * kFovyDeg * c::DEG);
  const Matrix view = look_at(cam);
  // as BeginMode3D, with our projection and view (EndMode3D restores the 2D state)
  rlDrawRenderBatchActive();
  rlMatrixMode(RL_PROJECTION);
  rlPushMatrix();
  rlMatrixMode(RL_MODELVIEW);
  rlLoadIdentity();
  rlMultMatrixf(MatrixToFloat(view));
  rlEnableDepthTest();

  // far pass: 1 unit = 1,000 km
  const bool orbit = f.phase == sim::Phase::Orbit;
  double far_near = 0.5 * altitude(cam.eye);
  if (orbit) far_near = std::min(far_near, 0.5 * norm(f.sat.r - cam.eye));
  far_near = std::max(far_near, 1.0);
  double extent = 2.0 * c::WGS84_A;  // the Sun's arrow, the ascent
  if (const Conic k = conic_of(f.sat); orbit && k.elliptic()) extent = std::max(extent, std::min(k.apoapsis(), 3e8));
  const double far_far = 1.05 * (norm(cam.eye) + extent);
  const Vec3 forward = normalized(cam.target - cam.eye);
  const Pass far_pass{.eye = cam.eye, .unit = kFarUnit, .px_per_tan = px_per_tan, .forward = forward,
                      .depth_lo = far_near};
  const Matrix far_proj = projection(aspect, far_near / kFarUnit, far_far / kFarUnit, kNearDepthShare, 1.0);
  load_projection(far_proj);
  draw_earth(far_pass, f);
  draw_ascent_path(far_pass, f);
  draw_ascent_marks(far_pass, f);
  if (orbit) {
    if (v.ground_track) draw_ground_track(far_pass, f);
    draw_orbit(far_pass, f);
  }
  const Vec3 sun_tip = orbit ? draw_sun_arrow(far_pass, f) : Vec3{};

  // near pass: the rocket at real size, in metres
  if (!orbit) {
    const double length = rocket_length(f), dist = norm(f.pose.r - cam.eye);
    const bool ahead = dot(f.pose.r - cam.eye, cam.target - cam.eye) > 0;
    if (length > 0 && ahead && length / dist * px_per_tan >= 0.5 && !earth_blocks(cam.eye, f.pose.r)) {
      const double near_near = std::max(0.05, 0.9 * (dist - length));
      const double near_far = std::max(1.1 * (dist + length), far_near);
      load_projection(projection(aspect, near_near, near_far, 0.0, kNearDepthShare));
      const Pass near_pass{.eye = cam.eye, .unit = kNearUnit, .px_per_tan = px_per_tan, .forward = forward,
                           .depth_hi = near_far};
      draw_ascent_path(near_pass, f);
      draw_rocket(near_pass, f);
    }
  }
  EndMode3D();
  rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());

  if (orbit) sun_label(far_proj, view, far_pass, sun_tip, rect);
}

void unload_scene() { unload_earth(); }

}  // namespace fts::app
