#pragma once
// The 3D view of the playback screen (design 8.3): the Earth with its grid and day/night side,
// the ascent path coloured by stage with the stage separation points, the rocket at real size,
// and in the orbit phase the current two-body orbit, the satellite, the Sun's direction and
// the ground track. Three cameras (rocket / satellite follow, whole Earth, launch site); a
// mouse drag turns the camera, the wheel zooms.
//
// Precision (overall design 7.4): world positions stay double (ECI, metres) and are made
// relative to the camera before they become float. Two passes with their own clip planes and
// separate parts of the depth range: the far scene (1 unit = 1,000 km) and the near scene
// (the rocket, metres).
#include <optional>
#include <vector>

#include "fts/sim/mission.hpp"
#include "fts/sim/mission_types.hpp"
#include "fts/sim/playback.hpp"
#include "mass_model.hpp"  // d3::MassModel: the flown vehicle's outline and centre of mass

namespace fts::app {

enum class SceneCamera { Follow, Earth, Site };  // 로켓 따라가기, 지구 전체, 발사장
inline constexpr int kSceneCameras = 3;

// What the scene needs from a result, computed once.
struct SceneData {
  std::optional<d3::MassModel> mass;   // the flown vehicle (rocket, payload mass of the inputs)
  double t_fairing_sep = 0;            // world time of the fairing separation (+inf: none)
  Vec3 site_ecef;                      // launch site on the ellipsoid, Earth-fixed [m]
  Vec3 downrange_ecef{1, 0, 0};        // unit horizontal direction of the flight at the site
  std::vector<Vec3> path_ecef;         // ascent samples, Earth-fixed [m] (drawn turning with the Earth)
  std::vector<Vec3> separation_ecef;   // stage separation points, Earth-fixed [m]
};
SceneData make_scene_data(const sim::MissionResult& r, const sim::MissionInputs& in);

// A camera orbiting its target: yaw and pitch [rad] in the mode's frame, distance [m].
struct ViewControl {
  double yaw = 0, pitch = 0, dist = 1;
};

struct SceneView {
  SceneCamera mode = SceneCamera::Follow;
  ViewControl control[kSceneCameras];      // per SceneCamera
  sim::Phase phase = sim::Phase::Ascent;  // the phase the distances were set for
  bool ground_track = true;               // orbit phase: the last 3 revolutions
  bool dragging = false;                  // a drag that started in the view
};

// The 3D view's place in the window [px, screen coordinates].
struct ViewRect {
  float x = 0, y = 0, w = 0, h = 0;
};

// Sets mode m's camera to its default for the result at time t.
void reset_camera(SceneView& v, SceneCamera m, const sim::MissionResult& r, const SceneData& d, double t);
// Mouse drag (left button) turns, the wheel zooms the current camera, while the mouse is over
// the view and ImGui does not want the mouse.
void handle_camera_input(SceneView& v, const ViewRect& rect);
// Draws the scene at world time t into rect (before ImGui renders); nothing for an empty rect.
// Resets the follow and whole-Earth distances when the phase changes.
void draw_scene(SceneView& v, const SceneData& d, const sim::MissionResult& r, double t, const ViewRect& rect);
// Frees the GPU resources (the Earth shader and mesh). Before CloseWindow.
void unload_scene();

}  // namespace fts::app
