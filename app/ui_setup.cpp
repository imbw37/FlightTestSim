// Setup screen (design 8.1): rocket, launch, target, satellite, solar activity, duration.
// The start button is gated by validate_inputs and the data folder.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "app_state.hpp"
#include "fts/sim/app_logic.hpp"
#include "fts/sim/input_check.hpp"
#include "fts/sim/settings_json.hpp"
#include "ui_common.hpp"

namespace fts::app {

namespace {

struct Duration {
  double days;
  const char* label;
};
constexpr Duration kDurations[] = {
    {365, "1년(365일)"},
    {1826, "5년(1,826일)"},
    {3652, "10년(3,652일)"},
    {7305, "재진입까지(최대 20년, 7,305일)"},
};

float field_width() { return ImGui::GetFontSize() * 6.0f; }

// A number field followed by its unit; true when edited. Formats are "%.10g": ImGui keeps the
// typed value and the format only rounds what is shown, so a shorter format would hide digits
// the run uses (0.0225 shown as 0.022; plain "%g" showed six digits, 23.98333333 as 23.9833).
bool number(const char* id, double* value, const char* format, const char* unit) {
  ImGui::SetNextItemWidth(field_width());
  const bool changed = ImGui::InputDouble(id, value, 0.0, 0.0, format);
  if (unit && *unit) {
    ImGui::SameLine(0, ImGui::GetStyle().ItemInnerSpacing.x);
    ImGui::TextUnformatted(unit);
  }
  return changed;
}

bool integer(const char* id, int* value, const char* format, const char* unit) {
  ImGui::SetNextItemWidth(ImGui::GetFontSize() * 3.0f);
  const bool changed = ImGui::InputScalar(id, ImGuiDataType_S32, value, nullptr, nullptr, format);
  ImGui::SameLine(0, ImGui::GetStyle().ItemInnerSpacing.x);
  ImGui::TextUnformatted(unit);
  return changed;
}

void label(const char* text) {
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted(text);
  ImGui::SameLine();
}

void gap() { ImGui::SameLine(0, ImGui::GetFontSize() * 1.5f); }

// A row of the form: [group] then its fields.
void group(const char* name) {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(0);
  ImGui::AlignTextToFramePadding();
  ImGui::Text("[%s]", name);
  ImGui::TableSetColumnIndex(1);
}

void rocket_row(sim::MissionInputs& in) {
  group("로켓");
  label("예시 로켓:");
  if (ImGui::RadioButton("A 소형 2단", in.rocket == sim::RocketId::A) && in.rocket != sim::RocketId::A)
    sim::apply_rocket_defaults(in, sim::RocketId::A, in.kind);
  ImGui::SameLine();
  if (ImGui::RadioButton("B 중형 3단", in.rocket == sim::RocketId::B) && in.rocket != sim::RocketId::B)
    sim::apply_rocket_defaults(in, sim::RocketId::B, in.kind);
  gap();
  label("탑재 질량");
  number("##payload", &in.payload_kg, "%.10g", "kg");
}

// A further row of the group above (empty name column).
void next_row() {
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(1);
}

void date_time(sim::MissionInputs& in, const char* time_label);

void mode_row(sim::MissionInputs& in) {
  group("모드");
  if (ImGui::RadioButton("로켓 발사", in.mode == sim::MissionMode::Launch)) in.mode = sim::MissionMode::Launch;
  ImGui::SameLine();
  if (ImGui::RadioButton("위성만 계산", in.mode == sim::MissionMode::SatelliteOnly))
    in.mode = sim::MissionMode::SatelliteOnly;
  gap();
  ImGui::AlignTextToFramePadding();
  ImGui::TextDisabled(in.mode == sim::MissionMode::Launch
                          ? "로켓으로 위성을 궤도에 올린 뒤 궤도를 계산합니다."
                          : "로켓 없이, 입력한 궤도에서 위성의 궤도만 계산합니다(명령줄 도구 fts_orbit과 같은 계산).");
}

void satellite_orbit_rows(sim::MissionInputs& in) {
  sim::SatelliteOrbitInputs& o = in.sat;
  group("시작");
  date_time(in, "그리니치 기준 지방 태양시");
  group("궤도");
  label("근지점 고도");
  number("##sat_per", &o.perigee_km, "%.10g", "km");
  ImGui::SameLine();
  label("원지점 고도");
  number("##sat_apo", &o.apogee_km, "%.10g", "km (적도 반지름 6,378.137 km 기준, 근지점 120 km 이상)");
  next_row();
  label("경사각");
  number("##sat_inc", &o.incl_deg, "%.10g", "°");
  ImGui::SameLine();
  label("승교점 적경");
  number("##sat_raan", &o.raan_deg, "%.10g", "°");
  ImGui::SameLine();
  label("근지점 인수");
  number("##sat_argp", &o.argp_deg, "%.10g", "°");
  ImGui::SameLine();
  label("평균 근점 이각");
  number("##sat_ma", &o.mean_anomaly_deg, "%.10g", "°");
}

void launch_row(sim::MissionInputs& in) {
  group("발사");
  label("위도");
  number("##lat", &in.site_lat_deg, "%.10g", "°");
  gap();
  label("경도");
  number("##lon", &in.site_lon_deg, "%.10g", "°");
  gap();
  date_time(in, "지방 태양시");
}

// Date and local solar time (launch site's, or Greenwich's in the satellite-only mode).
void date_time(sim::MissionInputs& in, const char* time_label) {
  label("날짜");
  integer("##month", &in.month, "%d", "월");
  ImGui::SameLine();
  integer("##day", &in.day, "%d", "일");
  gap();
  label(time_label);
  // hours and minutes of local_solar_hour
  int hour = static_cast<int>(std::floor(in.local_solar_hour));
  int minute = static_cast<int>(std::lround((in.local_solar_hour - hour) * 60));
  if (minute == 60) {
    ++hour;
    minute = 0;
  }
  bool changed = integer("##hour", &hour, "%02d", "시");
  ImGui::SameLine();
  changed |= integer("##minute", &minute, "%02d", "분");
  if (changed) in.local_solar_hour = hour + std::clamp(minute, 0, 59) / 60.0;
}

void target_rows(sim::MissionInputs& in) {
  group("목표");
  if (ImGui::RadioButton("원궤도", in.kind == sim::TargetKind::Circular) && in.kind != sim::TargetKind::Circular)
    sim::apply_rocket_defaults(in, in.rocket, sim::TargetKind::Circular);
  ImGui::SameLine();
  if (ImGui::RadioButton("타원", in.kind == sim::TargetKind::Elliptical) && in.kind != sim::TargetKind::Elliptical)
    sim::apply_rocket_defaults(in, in.rocket, sim::TargetKind::Elliptical);
  gap();
  if (in.kind == sim::TargetKind::Circular) {
    label("고도");
    number("##alt", &in.alt_km, "%.10g", "km");
  } else {
    label("근지점");
    number("##perigee", &in.perigee_km, "%.10g", "km");
    gap();
    label("원지점");
    number("##apogee", &in.apogee_km, "%.10g", "km");
  }

  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(1);
  ImGui::TextUnformatted(sim::target_range_text().c_str());
  ImGui::TextDisabled("목표 고도는 궤도 고도(적도 반지름 6,378.137 km 기준)입니다.");

  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(1);
  label("경사각");
  number("##incl", &in.incl_deg, "%.10g", "°");
  if (std::fabs(in.site_lat_deg) < 90) {  // rounded inwards: a value read off the line is accepted
    gap();
    ImGui::AlignTextToFramePadding();
    ImGui::Text("갈 수 있는 범위: %s", sim::inclination_range_text(in.site_lat_deg).c_str());
  }

  // The two solutions of the launch-direction formula (decision 0007 section 2.3): heading
  // north (the default) or south at lift-off, both reaching the same inclination.
  ImGui::TableNextRow();
  ImGui::TableSetColumnIndex(1);
  label("발사 방향");
  if (ImGui::RadioButton("북쪽으로", in.launch == sim::LaunchSolution::North)) in.launch = sim::LaunchSolution::North;
  ImGui::SameLine();
  if (ImGui::RadioButton("남쪽으로", in.launch == sim::LaunchSolution::South)) in.launch = sim::LaunchSolution::South;
  gap();
  ImGui::AlignTextToFramePadding();
  ImGui::TextDisabled("같은 경사각으로 가는 두 방향입니다. 발사 방위각은 결과 요약에 나옵니다.");
}

void satellite_row(sim::MissionInputs& in) {
  group("위성");
  label("항력계수×면적÷질량");
  number("##drag", &in.drag_bc, "%.10g", "m²/kg");
  gap();
  label("복사압 계수×면적÷질량");
  number("##srp", &in.srp_bc, "%.10g", "m²/kg");
}

void solar_row(sim::MissionInputs& in) {
  group("태양");
  label("F10.7 최저");
  number("##fmin", &in.solar.f_min, "%.10g", "");
  ImGui::SameLine();
  label("최고");
  number("##fmax", &in.solar.f_max, "%.10g", "");
  gap();
  label("Ap");
  number("##ap", &in.solar.ap, "%.10g", "");
  gap();
  label("주기 시작 위치");
  number("##phase", &in.solar.phase0, "%.10g", "(0 = 극소, 0.36 = 극대)");
}

void disturbance_rows(sim::MissionInputs& in) {
  sim::DisturbanceInputs& d = in.dist;
  group("외란");
  ImGui::AlignTextToFramePadding();
  ImGui::TextDisabled("선택, 기본 꺼짐. 6자유도 비행에만 들어가고 발사 전 계획은 모릅니다(결정 0006 2.8).");
  next_row();
  ImGui::Checkbox("추력 비정렬", &d.misalign_on);
  ImGui::BeginDisabled(!d.misalign_on);
  ImGui::SameLine();
  number("##misalign", &d.misalign_deg, "%.10g", "°");
  ImGui::SameLine();
  label("방위");
  number("##misalign_az", &d.misalign_az_deg, "%.10g", "° (비정렬 각 0 ~ 0.40°)");
  ImGui::EndDisabled();
  next_row();
  ImGui::Checkbox("분리 각속도", &d.sep_rate_on);
  ImGui::BeginDisabled(!d.sep_rate_on);
  ImGui::SameLine();
  label("피치");
  number("##sep_p", &d.sep_pitch_dps, "%.10g", "°/s");
  ImGui::SameLine();
  label("요");
  number("##sep_y", &d.sep_yaw_dps, "%.10g", "°/s (축마다 -2 ~ 2°/s)");
  ImGui::EndDisabled();
  next_row();
  label("돌풍:");
  if (ImGui::RadioButton("없음", d.gust == sim::GustModel::None)) d.gust = sim::GustModel::None;
  ImGui::SameLine();
  if (ImGui::RadioButton("고전 모형", d.gust == sim::GustModel::Classical)) d.gust = sim::GustModel::Classical;
  ImGui::SameLine();
  if (ImGui::RadioButton("1997 모형", d.gust == sim::GustModel::Model1997)) d.gust = sim::GustModel::Model1997;
  ImGui::BeginDisabled(d.gust == sim::GustModel::None);
  gap();
  label(d.gust == sim::GustModel::Classical ? "두께" : "반폭");
  number("##gust_size", &d.gust_size_m, "%.10g", d.gust == sim::GustModel::Classical ? "m (60 ~ 300)" : "m (150, 300)");
  ImGui::SameLine();
  label("바닥 고도");
  number("##gust_base", &d.gust_base_km, "%.10g", "km (2 ~ 14)");
  ImGui::SameLine();
  label("방향");
  number("##gust_dir", &d.gust_dir_deg, "%.10g", "° (발사 방향 기준, 90 = 옆바람)");
  ImGui::EndDisabled();
}

void duration_row(sim::MissionInputs& in) {
  group("기간");
  bool listed = false;
  for (const Duration& d : kDurations) {
    if (&d != kDurations) ImGui::SameLine();
    listed |= in.orbit_days == d.days;
    if (ImGui::RadioButton(d.label, in.orbit_days == d.days)) in.orbit_days = d.days;
  }
  if (!listed) {  // --days of the auto-demo mode
    gap();
    ImGui::AlignTextToFramePadding();
    ImGui::Text("(명령줄 지정: %g일)", in.orbit_days);
  }
}

// The settings files next to the program (design 4.1, plan 2026-12-19 decision 2): save under a
// name, load from the folder's list. Loading replaces every input; a file that cannot be used
// leaves the inputs as they are and says why.
void settings_files(AppState& app) {
  namespace fs = std::filesystem;
  const fs::path dir = app.exe_dir / "settings";
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("설정 파일");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(ImGui::GetFontSize() * 12.0f);
  ImGui::InputTextWithHint("##settings_name", "이름", app.settings_name, sizeof app.settings_name);
  ImGui::SameLine();
  const std::string name = app.settings_name;
  const std::string why_name = sim::check_settings_name(name);
  const std::string why_inputs = sim::validate_inputs(app.inputs);
  ImGui::BeginDisabled(!why_name.empty() || !why_inputs.empty() || app.exe_dir.empty());
  if (ImGui::Button("저장")) {
    std::error_code ec;
    fs::create_directories(dir, ec);
    const fs::path file = dir / sim::utf8_path(name + ".json");
    std::ofstream out(file, std::ios::binary);
    out << sim::settings_to_json(app.inputs) << "\n";
    out.close();
    app.settings_message = out ? "저장했습니다: " + sim::path_utf8(file) : "저장하지 못했습니다: " + sim::path_utf8(file);
  }
  ImGui::EndDisabled();

  const std::vector<std::string> names = sim::list_settings(dir);
  if (app.settings_pick >= static_cast<int>(names.size())) app.settings_pick = -1;
  ImGui::SameLine(0, ImGui::GetFontSize() * 2);
  ImGui::SetNextItemWidth(ImGui::GetFontSize() * 12.0f);
  const char* preview = app.settings_pick >= 0 ? names[app.settings_pick].c_str() : (names.empty() ? "(저장한 설정 없음)" : "고르십시오");
  if (ImGui::BeginCombo("##settings_list", preview)) {
    for (int k = 0; k < static_cast<int>(names.size()); ++k)
      if (ImGui::Selectable(names[k].c_str(), k == app.settings_pick)) app.settings_pick = k;
    ImGui::EndCombo();
  }
  ImGui::SameLine();
  ImGui::BeginDisabled(app.settings_pick < 0);
  if (ImGui::Button("불러오기")) {
    const fs::path file = dir / sim::utf8_path(names[app.settings_pick] + ".json");
    std::ifstream in(file, std::ios::binary);
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    std::string why;
    if (!in && text.empty()) {
      app.settings_message = "읽지 못했습니다: " + sim::path_utf8(file);
    } else if (const std::optional<sim::MissionInputs> loaded = sim::settings_from_json(text, &why)) {
      app.inputs = *loaded;
      std::snprintf(app.settings_name, sizeof app.settings_name, "%s", names[app.settings_pick].c_str());
      app.settings_message = "불러왔습니다: " + sim::path_utf8(file);
    } else {
      app.settings_message = why + " (" + sim::path_utf8(file) + ")";
    }
  }
  ImGui::EndDisabled();
  if (!why_name.empty() && !name.empty()) {
    ImGui::SameLine(0, ImGui::GetFontSize() * 2);
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", why_name.c_str());
  }
  if (!app.settings_message.empty()) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", app.settings_message.c_str());
  }
}

std::string join(const std::vector<std::filesystem::path>& paths) {
  std::string s;
  for (const std::filesystem::path& p : paths) s += (s.empty() ? "" : ", ") + sim::path_utf8(p);
  return s.empty() ? "(실행 파일 위치를 알 수 없음)" : s;
}

}  // namespace

void draw_setup(AppState& app, float top) {
  if (begin_screen("##setup", top)) {
    sim::MissionInputs& in = app.inputs;
    ImGui::SeparatorText("설정");
    if (ImGui::BeginTable("setup", 2, ImGuiTableFlags_SizingFixedFit)) {
      ImGui::TableSetupColumn("group", ImGuiTableColumnFlags_WidthFixed);
      ImGui::TableSetupColumn("fields", ImGuiTableColumnFlags_WidthStretch);
      mode_row(in);
      if (in.mode == sim::MissionMode::Launch) {
        rocket_row(in);
        launch_row(in);
        target_rows(in);
      } else {
        satellite_orbit_rows(in);
      }
      satellite_row(in);
      solar_row(in);
      duration_row(in);
      if (in.mode == sim::MissionMode::Launch) disturbance_rows(in);
      ImGui::EndTable();
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::Spacing();
    settings_files(app);
    ImGui::Spacing();
    const std::string why = sim::validate_inputs(in);
    if (!app.data_dir) error_text("data 폴더를 찾지 못했습니다: " + join(app.data_searched));
    if (!why.empty()) error_text(why);
    if (!app.run_error.empty()) error_text("지난 계산이 끝나지 못했습니다: " + app.run_error);

    const bool blocked = !app.data_dir || !why.empty() || app.runner.active();
    ImGui::BeginDisabled(blocked);
    if (ImGui::Button("계산 시작", {ImGui::GetFontSize() * 8.0f, ImGui::GetFrameHeight() * 1.4f})) start_mission(app);
    ImGui::EndDisabled();
  }
  end_screen();
}

}  // namespace fts::app
