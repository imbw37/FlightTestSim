// The Earth of the far pass: a proxy ellipsoid mesh 1.5 % larger than the WGS84 ellipsoid,
// drawn with shaders/earth.fs, which ray-casts the real surface per pixel (exact at the launch
// pad as from 100,000 km), draws the 15° latitude / longitude grid in the Earth-fixed frame
// and the day/night side from the Sun's direction, and writes the surface's depth.
// If the shader cannot be built, a plain blue ellipsoid is drawn instead.
#include <cmath>
#include <cstdio>
#include <numbers>

#include "render.hpp"
#include "rlgl.h"
#include "shaders.hpp"  // generated from shaders/earth.vs, earth.fs

namespace fts::app {

namespace {

constexpr double kProxyScale = 1.015;  // covers the ellipsoid between the mesh's vertices
constexpr int kRings = 48, kSlices = 96;

struct EarthGpu {
  bool loaded = false;
  bool shader_ok = false;
  Mesh proxy{};
  Material material{};
  int loc_center = -1, loc_surface = -1, loc_zscale = -1, loc_sun = -1, loc_angle = -1;
};

EarthGpu& gpu() {
  static EarthGpu g;
  return g;
}

void load(EarthGpu& g) {
  g.loaded = true;
  g.proxy = GenMeshSphere(1.0f, kRings, kSlices);  // uploaded to the GPU
  g.material = LoadMaterialDefault();
  const Shader s = LoadShaderFromMemory(shaders::kEarthVs, shaders::kEarthFs);
  g.shader_ok = IsShaderValid(s) && s.id != rlGetShaderIdDefault();
  if (!g.shader_ok) {
    std::fprintf(stderr, "FlightTestSim: the Earth shader did not build; drawing a plain Earth\n");
    g.material.maps[MATERIAL_MAP_DIFFUSE].color = {40, 90, 160, 255};
    return;
  }
  g.material.shader = s;
  g.loc_center = GetShaderLocation(s, "centerS");
  g.loc_surface = GetShaderLocation(s, "surfaceC");
  g.loc_zscale = GetShaderLocation(s, "zScale");
  g.loc_sun = GetShaderLocation(s, "sunDir");
  g.loc_angle = GetShaderLocation(s, "earthAngle");
}

Matrix scale_translate(double sx, double sy, double sz, const Vector3& t) {
  Matrix m{};
  m.m0 = static_cast<float>(sx);
  m.m5 = static_cast<float>(sy);
  m.m10 = static_cast<float>(sz);
  m.m12 = t.x;
  m.m13 = t.y;
  m.m14 = t.z;
  m.m15 = 1.0f;
  return m;
}

}  // namespace

void draw_earth(const Pass& far_pass, const Frame& f) {
  EarthGpu& g = gpu();
  if (!g.loaded) load(g);
  const Vector3 center = far_pass.at({0, 0, 0});
  const double a = c::WGS84_A / far_pass.unit, b = kEarthB / far_pass.unit;
  if (!g.shader_ok) {
    DrawMesh(g.proxy, g.material, scale_translate(a, a, b, center));
    return;
  }
  // centre relative to the camera with z scaled by a/b, and |centre|^2 - a^2, in double
  const double zs = c::WGS84_A / kEarthB;
  const Vec3 cs{-far_pass.eye.x / far_pass.unit, -far_pass.eye.y / far_pass.unit, -far_pass.eye.z / far_pass.unit * zs};
  const float center_s[3] = {static_cast<float>(cs.x), static_cast<float>(cs.y), static_cast<float>(cs.z)};
  const float surface_c = static_cast<float>(dot(cs, cs) - a * a);
  const float zscale = static_cast<float>(zs);
  const float sun[3] = {static_cast<float>(f.sun.x), static_cast<float>(f.sun.y), static_cast<float>(f.sun.z)};
  const float angle = static_cast<float>(std::remainder(f.theta, 2 * std::numbers::pi));
  const Shader& s = g.material.shader;
  SetShaderValue(s, g.loc_center, center_s, SHADER_UNIFORM_VEC3);
  SetShaderValue(s, g.loc_surface, &surface_c, SHADER_UNIFORM_FLOAT);
  SetShaderValue(s, g.loc_zscale, &zscale, SHADER_UNIFORM_FLOAT);
  SetShaderValue(s, g.loc_sun, sun, SHADER_UNIFORM_VEC3);
  SetShaderValue(s, g.loc_angle, &angle, SHADER_UNIFORM_FLOAT);
  // Both faces: the back faces cover the Earth when the camera is inside the proxy (low).
  rlDisableBackfaceCulling();
  DrawMesh(g.proxy, g.material, scale_translate(a * kProxyScale, a * kProxyScale, b * kProxyScale, center));
  rlEnableBackfaceCulling();
}

void unload_earth() {
  EarthGpu& g = gpu();
  if (!g.loaded) return;
  UnloadMesh(g.proxy);
  UnloadMaterial(g.material);  // and the shader, when it is not raylib's default
  g = EarthGpu{};
}

}  // namespace fts::app
