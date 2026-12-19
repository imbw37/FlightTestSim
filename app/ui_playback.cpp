// Playback screen (design 8.3): the 3D view on the left with the collapsible graph section
// under it, an information column on the right (the playback time, the phase, the outcome,
// then the readouts, the insertion table and the event list of ui_panels.cpp) and the control
// bar at the bottom: ▶/||, the time bar (the ascent stretched over its first 20 %, marks at
// the stage separations, the payload separation and the reentry), the current phase's speeds,
// the camera, the ground track and 설정으로 at the right end of the second row (always
// visible, also when the information column scrolls).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <string>

#include "app_state.hpp"
#include "fts/sim/playback.hpp"
#include "imgui.h"
#include "raylib.h"
#include "ui_common.hpp"
#include "ui_panels.hpp"

namespace fts::app {

namespace {

constexpr double kMaxFrameDt = 0.1;        // s of wall time per frame at most (after a stall)
constexpr double kSpeeds[] = {1, 10, 100};  // ascent x, orbit days per second
constexpr float kMarkHoverPx = 5.0f;
constexpr ImGuiWindowFlags kPanelFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse |
                                         ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus;

const char* camera_name(SceneCamera m) {
  switch (m) {
    case SceneCamera::Follow:
      return "로켓 따라가기";
    case SceneCamera::Earth:
      return "지구 전체";
    case SceneCamera::Site:
      break;
  }
  return "발사장";
}

void setup(AppState& app) {
  PlaybackState& pb = app.playback;
  pb.clock = sim::PlaybackClock(sim::make_timeline(app.result));
  pb.clock.paused = false;  // plays from lift-off
  pb.marks = sim::time_marks(app.result);
  pb.scene = make_scene_data(app.result, app.inputs);
  pb.view = SceneView{};
  const bool satellite_only = app.result.mode == sim::MissionMode::SatelliteOnly;
  if (satellite_only) pb.view.mode = SceneCamera::Earth;  // no rocket, no launch site
  for (SceneCamera m : {SceneCamera::Follow, SceneCamera::Earth, SceneCamera::Site}) {
    if (satellite_only && m == SceneCamera::Site) continue;
    reset_camera(pb.view, m, app.result, pb.scene, pb.clock.t());
  }
  pb.ready = true;
}

ImU32 mark_color(sim::MarkKind k) {
  switch (k) {
    case sim::MarkKind::StageSeparation:
      return IM_COL32(255, 255, 255, 230);
    case sim::MarkKind::PayloadSeparation:
      return IM_COL32(120, 230, 140, 255);
    case sim::MarkKind::FlightEnd:
      break;
    case sim::MarkKind::Reentry:
      return IM_COL32(255, 110, 90, 255);
  }
  return IM_COL32(255, 170, 60, 255);
}

// The time bar: drag to seek; hover for the time (or the mark) under the mouse.
void time_bar(PlaybackState& pb, float width) {
  const sim::Timeline& tl = pb.clock.timeline();
  const ImVec2 p0 = ImGui::GetCursorScreenPos();
  const float h = ImGui::GetFrameHeight();
  width = std::max(width, 1.0f);
  ImGui::InvisibleButton("##timebar", {width, h});
  const float mouse_x = ImGui::GetIO().MousePos.x;
  if (ImGui::IsItemActive()) pb.clock.seek(sim::bar_time(tl, (mouse_x - p0.x) / width));
  const auto x_of = [&](double t) { return p0.x + width * static_cast<float>(sim::bar_fraction(tl, t)); };

  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float y0 = p0.y + h * 0.32f, y1 = p0.y + h * 0.68f, split = x_of(tl.t_sep), now = x_of(pb.clock.t());
  dl->AddRectFilled({p0.x, y0}, {split, y1}, IM_COL32(70, 60, 50, 255));       // ascent part
  dl->AddRectFilled({split, y0}, {p0.x + width, y1}, IM_COL32(45, 55, 75, 255));  // orbit part
  dl->AddRectFilled({p0.x, y0}, {now, y1}, IM_COL32(110, 160, 230, 255));        // played
  const sim::TimeMark* hovered = nullptr;
  for (const sim::TimeMark& m : pb.marks) {
    const float x = x_of(m.t);
    dl->AddLine({x, p0.y + 2}, {x, p0.y + h - 2}, mark_color(m.kind), 2.0f);
    if (ImGui::IsItemHovered() && std::fabs(mouse_x - x) <= kMarkHoverPx) hovered = &m;
  }
  dl->AddCircleFilled({now, 0.5f * (y0 + y1)}, h * 0.3f, IM_COL32(240, 240, 240, 255));
  if (ImGui::IsItemHovered()) {
    if (hovered)
      ImGui::SetTooltip("%s  %s", hovered->label_ko.c_str(), time_text(tl, hovered->t).c_str());
    else
      ImGui::SetTooltip("%s", time_text(tl, sim::bar_time(tl, (mouse_x - p0.x) / width)).c_str());
  }
}

void speed_buttons(PlaybackState& pb, sim::Phase phase) {
  const bool orbit = phase == sim::Phase::Orbit;
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("배속");
  for (double x : kSpeeds) {
    char label[32];
    std::snprintf(label, sizeof label, orbit ? "%g일/초" : "×%g", x);
    const bool on = (orbit ? pb.clock.speed_orbit_days_per_s() : pb.clock.speed_ascent()) == x;
    ImGui::SameLine();
    if (on) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
    if (ImGui::Button(label)) {
      if (orbit) pb.clock.set_speed_orbit_days_per_s(x);
      else pb.clock.set_speed_ascent(x);
    }
    if (on) ImGui::PopStyleColor();
  }
}

// The right column.
void info_panel(AppState& app, const ImVec2& pos, const ImVec2& size) {
  PlaybackState& pb = app.playback;
  const sim::Timeline& tl = pb.clock.timeline();
  ImGui::SetNextWindowPos(pos);
  ImGui::SetNextWindowSize(size);
  if (ImGui::Begin("##playback_info", nullptr, kPanelFlags)) {
    ImGui::SeparatorText("재생");
    const bool ascent = sim::phase_at(tl, pb.clock.t()) == sim::Phase::Ascent;
    ImGui::Text("%s   %s", ascent ? "상승" : "궤도", time_text(tl, pb.clock.t(), !ascent).c_str());
    outcome_lines(app);  // outcome sentences (incl. a cancelled orbit run), 결과 요약, 결과 저장
    info_details(pb, app.result, app.inputs);
  }
  ImGui::End();
}

// The graph section's height in a body of body_h px: a third of it (at least 12 lines, at most
// half) while open, its header row while closed. The 3D view above gives up that height.
float graph_height(bool open, float body_h) {
  const float header = ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().WindowPadding.y;
  const float h = open ? std::min(std::max(body_h * 0.32f, ImGui::GetFontSize() * 12), body_h * 0.5f) : header;
  return std::min(std::max(h, header), body_h);
}

void graph_window(PlaybackState& pb, const sim::MissionResult& r, const ImVec2& pos, const ImVec2& size) {
  ImGui::SetNextWindowPos(pos);
  ImGui::SetNextWindowSize(size);
  pb.graphs.x = pos.x, pb.graphs.y = pos.y, pb.graphs.w = size.x, pb.graphs.h = size.y;
  if (ImGui::Begin("##playback_graphs", nullptr, kPanelFlags | ImGuiWindowFlags_NoScrollbar)) graph_section(pb, r);
  ImGui::End();
}

// The bottom bar. Returns true when 설정으로 was pressed.
bool control_bar(PlaybackState& pb, const sim::MissionResult& r, const ImVec2& pos, const ImVec2& size) {
  bool back = false;
  ImGui::SetNextWindowPos(pos);
  ImGui::SetNextWindowSize(size);
  if (ImGui::Begin("##playback_controls", nullptr, kPanelFlags)) {
    const sim::Timeline& tl = pb.clock.timeline();
    const ImGuiStyle& style = ImGui::GetStyle();
    const float line_right = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x;
    // ▶ at the end starts again from lift-off
    const char* play = pb.clock.paused ? "▶" : "||";  // ASCII: every font has it (U+275A was missing)
    if (ImGui::Button(play, {ImGui::GetFrameHeight() * 1.6f, 0})) {
      if (pb.clock.paused && pb.clock.at_end()) pb.clock.seek(tl.t_launch);
      pb.clock.paused = !pb.clock.paused;
    }
    ImGui::SameLine();
    const std::string now = time_text(tl, pb.clock.t(), sim::phase_at(tl, pb.clock.t()) == sim::Phase::Orbit);
    const float text_w = ImGui::CalcTextSize("T+ 7305일 00:00:00").x;
    const float gap = style.ItemSpacing.x + ImGui::GetFrameHeight() * 0.3f;  // the knob overhangs the bar's end
    time_bar(pb, ImGui::GetContentRegionAvail().x - text_w - gap);
    ImGui::SameLine(0, gap);
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(now.c_str());

    speed_buttons(pb, sim::phase_at(tl, pb.clock.t()));
    ImGui::SameLine(0, ImGui::GetFontSize() * 2);
    ImGui::TextUnformatted("카메라");
    const bool satellite_only = r.mode == sim::MissionMode::SatelliteOnly;
    for (SceneCamera m : {SceneCamera::Follow, SceneCamera::Earth, SceneCamera::Site}) {
      if (satellite_only && m == SceneCamera::Site) continue;  // no launch site
      ImGui::SameLine();
      const char* name = satellite_only && m == SceneCamera::Follow ? "위성 따라가기" : camera_name(m);
      if (ImGui::RadioButton(name, pb.view.mode == m)) {  // also: back to its default view
        pb.view.mode = m;
        reset_camera(pb.view, m, r, pb.scene, pb.clock.t());
      }
    }
    ImGui::SameLine(0, ImGui::GetFontSize() * 2);
    ImGui::Checkbox("지상 궤적", &pb.view.ground_track);

    // right end of the second row (the time text is on the first): after the checkbox when narrow
    const char* back_label = "설정으로";
    const float back_w = ImGui::CalcTextSize(back_label).x + 2 * style.FramePadding.x;
    ImGui::SameLine(0, ImGui::GetFontSize() * 2);
    ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), line_right - back_w));
    back = ImGui::Button(back_label);
  }
  ImGui::End();
  return back;
}

}  // namespace

void draw_playback(AppState& app, float top) {
  if (!app.playback.ready) setup(app);
  PlaybackState& pb = app.playback;
  pb.clock.tick(std::min(static_cast<double>(GetFrameTime()), kMaxFrameDt));

  const ImGuiIO& io = ImGui::GetIO();
  const ImGuiStyle& style = ImGui::GetStyle();
  const float width = io.DisplaySize.x, height = io.DisplaySize.y;
  const float bar_h = 2 * ImGui::GetFrameHeight() + style.ItemSpacing.y + 2 * style.WindowPadding.y;
  const float panel_w = std::min(width * 0.4f, std::max(width * 0.22f, ImGui::GetFontSize() * 16));
  const float body_h = std::max(0.0f, height - top - bar_h);
  if (!app.graph_queue.empty()) {  // 결과 저장: this frame draws the next graph image
    pb.graphs.capture = true;
    pb.graphs.open = true;
    pb.graphs.shown = app.graph_queue.front().phase;
  }
  const float view_h = body_h - graph_height(pb.graphs.open, body_h);
  const ViewRect view{0, top, std::max(0.0f, width - panel_w), view_h};

  handle_camera_input(pb.view, view);
  draw_scene(pb.view, pb.scene, app.result, pb.clock.t(), view);
  info_panel(app, {view.w, top}, {width - view.w, body_h});
  if (!pb.graphs.capture) result_summary_window(app);  // nothing over the graphs while they are captured
  graph_window(pb, app.result, {0, top + view_h}, {view.w, body_h - view_h});
  const bool back = control_bar(pb, app.result, {0, top + body_h}, {width, height - top - body_h});
  if (back) back_to_setup(app);  // last: it clears the result and this state
}

void playback_show(AppState& app, double t, SceneCamera camera) {
  if (!app.playback.ready) setup(app);
  PlaybackState& pb = app.playback;
  pb.clock.seek(t);
  pb.clock.paused = true;
  pb.view.mode = camera;
  reset_camera(pb.view, camera, app.result, pb.scene, pb.clock.t());
}

}  // namespace fts::app
