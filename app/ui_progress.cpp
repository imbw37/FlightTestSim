// Progress screen (design 8.2): a bar per stage (planning, ascent, orbit), flight / program
// time, mean altitude, F10.7, the elapsed and the remaining (maximum) time, and cancel. During
// the planning or the ascent a cancel returns to the setup screen; during the orbit run it asks
// whether to play what was computed so far.
#include <algorithm>
#include <cstdio>
#include <optional>
#include <string>

#include "app_state.hpp"
#include "fts/sim/app_logic.hpp"
#include "ui_common.hpp"

namespace fts::app {

namespace {

constexpr double kDay = 86400.0;
constexpr double kMinFractionForEstimate = 0.01;  // below: no remaining-time estimate yet
constexpr const char* kAskTitle = "계산을 취소했습니다";

std::string mission_summary(const sim::MissionInputs& in) {
  char buf[256];
  const char* rocket = in.rocket == sim::RocketId::A ? "A" : "B";
  if (in.mode == sim::MissionMode::SatelliteOnly)
    std::snprintf(buf, sizeof buf, "위성만 계산 · 근지점 %g km · 원지점 %g km(적도 반지름 기준) · 경사각 %.1f° · 기간 %g일",
                  in.sat.perigee_km, in.sat.apogee_km, in.sat.incl_deg, in.orbit_days);
  else if (in.kind == sim::TargetKind::Circular)
    std::snprintf(buf, sizeof buf, "예시 로켓 %s · 탑재 %g kg · 원궤도 %g km(적도 반지름 기준) · 경사각 %.1f° · 기간 %g일", rocket,
                  in.payload_kg, in.alt_km, in.incl_deg, in.orbit_days);
  else
    std::snprintf(buf, sizeof buf, "예시 로켓 %s · 탑재 %g kg · 타원 %g × %g km(적도 반지름 기준) · 경사각 %.1f° · 기간 %g일", rocket,
                  in.payload_kg, in.perigee_km, in.apogee_km, in.incl_deg, in.orbit_days);
  return buf;
}

void stage_bar(double fraction, const char* overlay) {
  ImGui::ProgressBar(static_cast<float>(fraction), {ImGui::GetContentRegionAvail().x, 0}, overlay);
}

std::string percent(double fraction) {
  char buf[16];
  std::snprintf(buf, sizeof buf, "%.0f%%", fraction * 100);
  return buf;
}

// Modal after a cancel during the orbit run.
void ask_partial(AppState& app) {
  if (!ImGui::IsPopupOpen(kAskTitle)) ImGui::OpenPopup(kAskTitle);
  const ImGuiIO& io = ImGui::GetIO();
  ImGui::SetNextWindowPos({io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f}, ImGuiCond_Appearing, {0.5f, 0.5f});
  if (ImGui::BeginPopupModal(kAskTitle, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings)) {
    const double days = (app.result.orbit.end_time - app.result.insertion.sep_time) / kDay;
    ImGui::Text("궤도 계산을 %.1f일까지 하고 멈췄습니다.", days);
    ImGui::TextUnformatted("지금까지 계산한 결과로 재생할까요?");
    ImGui::Spacing();
    if (ImGui::Button("지금까지 결과로 재생")) {
      play_partial(app);
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("설정으로")) {
      back_to_setup(app);
      ImGui::CloseCurrentPopup();
    }
    ImGui::EndPopup();
  }
}

}  // namespace

void draw_progress(AppState& app, float top) {
  if (begin_screen("##progress", top)) {
    const sim::MissionProgress& p = app.runner.progress();
    const int stage = p.stage.load();
    const double fraction = p.fraction.load();
    const double sim_time = p.sim_time.load();
    const double mean_alt_km = p.mean_alt_km.load();
    const double f107 = p.f107.load();
    const double ascent_end = p.ascent_end_time.load();
    const bool orbit_started = ascent_end > 0;
    const bool running = app.runner.active();
    const double elapsed = running ? app.runner.elapsed_s() : app.run_wall_s;

    ImGui::SeparatorText("계산 진행");
    ImGui::TextUnformatted(mission_summary(app.inputs).c_str());
    ImGui::Spacing();

    char info[160];
    if (ImGui::BeginTable("stages", 3, ImGuiTableFlags_SizingFixedFit)) {
      ImGui::TableSetupColumn("name", ImGuiTableColumnFlags_WidthFixed);
      ImGui::TableSetupColumn("bar", ImGuiTableColumnFlags_WidthFixed, ImGui::GetContentRegionAvail().x * 0.4f);
      ImGui::TableSetupColumn("info", ImGuiTableColumnFlags_WidthStretch);

      const bool flight_started = stage >= sim::kStageAscent && stage != sim::kStageDone;
      if (app.inputs.mode == sim::MissionMode::Launch) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted("발사 전 계획");
      ImGui::TableNextColumn();
      if (stage == sim::kStagePlanning) {
        stage_bar(fraction, percent(fraction).c_str());
        std::snprintf(info, sizeof info, "계획 비행 %d회", p.plan_flights.load());
      } else if (flight_started || orbit_started) {
        stage_bar(1.0, "완료");
        std::snprintf(info, sizeof info, "계획 비행 %d회", p.plan_flights.load());
      } else {
        stage_bar(0.0, app.runner.cancel_requested() ? "취소됨" : "준비 중");
        info[0] = '\0';
      }
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(info);

      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted("상승 계산");
      ImGui::TableNextColumn();
      if (orbit_started) {
        stage_bar(1.0, "완료");
        if (app.ascent_wall_s >= 0)
          std::snprintf(info, sizeof info, "%.1f s 비행, 계산 %.0f s", ascent_end, app.ascent_wall_s);
        else  // the frame before update() has recorded the ascent's wall time
          std::snprintf(info, sizeof info, "%.1f s 비행", ascent_end);
      } else if (stage == sim::kStageAscent) {
        stage_bar(fraction, percent(fraction).c_str());
        std::snprintf(info, sizeof info, "비행 시간 %.1f s   F10.7 %.0f", sim_time, f107);
      } else {
        stage_bar(0.0, app.runner.cancel_requested() && flight_started ? "취소됨" : "대기");
        info[0] = '\0';
      }
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(info);
      }  // launch mode: planning and ascent rows

      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted("궤도 계산");
      ImGui::TableNextColumn();
      if (!orbit_started) {
        stage_bar(0.0, "대기");
        info[0] = '\0';
      } else {
        const bool stopped = app.runner.cancel_requested() || app.ask_partial;
        stage_bar(fraction, stopped ? "취소됨" : percent(fraction).c_str());
        std::snprintf(info, sizeof info, "프로그램 시간 %.1f일   평균 고도(지표 기준) %.0f km   F10.7 %.0f", sim_time / kDay,
                      mean_alt_km, f107);
      }
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted(info);
      ImGui::EndTable();
    }

    ImGui::Spacing();
    const float line_right = ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x;
    ImGui::AlignTextToFramePadding();
    ImGui::Text("지난 시간 %s", sim::clock_text(elapsed).c_str());
    if (running && (stage == sim::kStageAscent || stage == sim::kStageOrbit)) {
      // The current stage's linear estimate: an upper bound, the orbit run can end early at
      // reentry. The ascent's includes the planning time.
      const double stage_elapsed =
          stage == sim::kStageOrbit && app.ascent_wall_s >= 0 ? elapsed - app.ascent_wall_s : elapsed;
      const std::optional<double> left =
          fraction >= kMinFractionForEstimate ? sim::remaining_time_s(stage_elapsed, fraction) : std::nullopt;
      ImGui::SameLine(0, ImGui::GetFontSize() * 2);
      ImGui::Text("남은 시간(최대) %s (%s)", left ? sim::clock_text(*left).c_str() : "--:--",
                  stage == sim::kStageAscent ? "상승 계산" : "궤도 계산");
    }

    const bool cancelling = running && app.runner.cancel_requested();
    const char* cancel_label = cancelling ? "취소하는 중…" : "취소";
    const float button_w = ImGui::GetFontSize() * 7.0f;
    ImGui::SameLine();
    ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), line_right - button_w));  // right-aligned
    ImGui::BeginDisabled(!running || cancelling);
    if (ImGui::Button(cancel_label, {button_w, 0})) app.runner.cancel();
    ImGui::EndDisabled();

    if (app.ask_partial) ask_partial(app);
  }
  end_screen();
}

}  // namespace fts::app
