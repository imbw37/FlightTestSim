// The playback screen's readouts, insertion table, event list and graphs (design 8.3). Values
// with their units: km to 0.1, inclination and angles to 0.01°, days to 0.1.
#include "ui_panels.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

#include "fts/constants.hpp"
#include "fts/sim/readouts.hpp"
#include "fts/sim/result_summary.hpp"
#include "imgui.h"
#include "implot.h"
#include "ui_common.hpp"  // error_text

namespace fts::app {

namespace {

constexpr int kMaxGraphPoints = 2000;  // per line: longer series are thinned evenly (the last point kept)
constexpr int kMarkerPoints = 60;      // daily means up to this many also get markers (short runs)
constexpr ImPlotFlags kPlotFlags = ImPlotFlags_NoLegend | ImPlotFlags_NoMenus | ImPlotFlags_NoBoxSelect;
constexpr ImPlotSubplotFlags kSubplotFlags = ImPlotSubplotFlags_NoTitle | ImPlotSubplotFlags_LinkAllX;
constexpr float kPadX = 0.02f, kPadY = 0.08f;  // room around the data, so that its ends stay off the frame
const ImVec4 kNowLine{1.0f, 0.85f, 0.35f, 0.9f};

std::string text(const char* fmt, ...) IM_FMTARGS(1);
std::string text(const char* fmt, ...) {
  char buf[128];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, args);
  va_end(args);
  return buf;
}

std::string km_text(double km) {
  if (std::isinf(km) && km > 0) return "∞ (탈출 궤도)";
  if (!std::isfinite(km)) return "—";
  const double shown = std::round(km * 10) / 10;
  return text("%.1f km", shown == 0 ? 0.0 : shown);  // not "-0.0 km" (ground contact)
}

std::string deg_text(double deg) { return std::isfinite(deg) ? text("%.2f°", deg) : "—"; }

// A name column and value columns (headers shown only with TableHeadersRow).
bool begin_rows(const char* id, std::initializer_list<const char*> value_headers) {
  const int columns = 1 + static_cast<int>(value_headers.size());
  if (!ImGui::BeginTable(id, columns, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) return false;
  ImGui::TableSetupColumn("##name", ImGuiTableColumnFlags_WidthFixed);
  for (const char* h : value_headers) ImGui::TableSetupColumn(h);
  return true;
}

void row(std::initializer_list<std::string> cells) {
  ImGui::TableNextRow();
  for (const std::string& cell : cells) {
    ImGui::TableNextColumn();
    ImGui::TextUnformatted(cell.c_str());
  }
}

void ascent_rows(const sim::MissionResult& r, double t) {
  const sim::FlightReadout f = sim::ascent_readout(r, t);
  if (!begin_rows("##flight", {"##value"})) return;
  row({"비행 시간", text("%.1f s", f.t_flight)});
  row({"고도(지표 기준)", km_text(f.alt_km)});
  row({"속도(관성)", text("%.0f m/s", f.speed)});
  row({"마하", text("%.2f", f.mach)});
  row({"동압", text("%.1f kPa", f.q_kpa)});
  row({"추력 가속도", text("%.2f g", f.accel_g)});
  row({"받음각", deg_text(f.alpha_deg)});
  row({"짐벌각", deg_text(f.gimbal_deg)});
  row({"단 · 남은 추진제", text("%d단 · %.0f kg", f.stage + 1, f.prop_kg)});
  ImGui::EndTable();
}

void orbit_rows(const sim::MissionResult& r, double t) {
  const sim::OrbitReadout o = sim::orbit_readout(r, t);
  if (!begin_rows("##orbit", {"##value"})) return;
  const bool sat_only = r.mode == sim::MissionMode::SatelliteOnly;
  row({sat_only ? "계산 시작 후" : "분리 후", text("%.1f일", o.days)});
  row({"평균 고도(지표 기준)", o.has_daily ? text("%.1f km (%d일째 일평균)", o.mean_alt_km, o.day) : "아직 없음"});
  row({"F10.7", o.has_daily ? text("%.1f (일평균)", o.f107) : "아직 없음"});
  row({"근지점 고도(순간, 적도 반지름 기준)", km_text(o.perigee_km) + sim::below_surface_note(o.perigee_km)});
  row({"원지점 고도(순간, 적도 반지름 기준)", km_text(o.apogee_km)});
  row({"경사각", deg_text(o.incl_deg)});
  row({"승교점 적경", deg_text(o.raan_deg)});
  row({"재진입", o.reentered ? text(sat_only ? "계산 시작 후 %.1f일" : "분리 후 %.1f일", o.reentry_day)
                             : "없음 (계산한 기간 안)"});
  ImGui::EndTable();
}

// The separation state's two-body orbit against the target (design 8.3), and which altitude
// is measured from where: the daily means and the ascent altitude are geodetic, the rest from
// the equatorial radius.
void insertion_table(const sim::InsertionSummary& s, const sim::MissionInputs& in) {
  const bool circular = in.kind == sim::TargetKind::Circular;
  if (!begin_rows("##insertion", {"투입", "목표"})) return;
  ImGui::TableHeadersRow();
  row({"근지점 고도", km_text(s.perigee_km) + sim::below_surface_note(s.perigee_km),
       circular ? km_text(in.alt_km) : km_text(in.perigee_km)});
  row({"원지점 고도", km_text(s.apogee_km), km_text(circular ? in.alt_km : in.apogee_km)});
  row({"경사각", deg_text(s.incl_deg), deg_text(in.incl_deg)});
  ImGui::EndTable();
  ImGui::PushTextWrapPos(0.0f);
  ImGui::TextDisabled(
      "목표, 투입 궤도, 근지점·원지점 고도는 적도 반지름 6,378.137 km에서 잰 값이고, 평균 고도와 "
      "상승 중의 고도는 지표(타원체)에서 잰 높이입니다. 둘은 적도에서 같고 극에서는 지표 기준 고도가 "
      "약 21 km 크므로, 궤도가 그대로여도 몇 km 다를 수 있습니다.");
  ImGui::PopTextWrapPos();
}

// Events in time order: passed ones in normal text, the latest of them selected, later ones
// dimmed. A click seeks there, the path the time bar takes (the speed set follows the phase).
// The list scrolls the selected row into view on the frame it changes (playback, a seek, a
// click, the first frame), and leaves the scrolling to the user in between.
void event_list(PlaybackState& pb, const sim::MissionResult& r, float height) {
  const sim::Timeline& tl = pb.clock.timeline();
  const double now = pb.clock.t();
  const std::vector<sim::MissionEvent>& ev = r.events;
  // of events at the same time, the one the user clicked (else the latest)
  const int selected = sim::highlighted_event(ev, now, pb.event_clicked);
  ImGui::BeginChild("##events", {0, height}, ImGuiChildFlags_Borders);
  if (ImGui::BeginTable("##event_rows", 2, ImGuiTableFlags_SizingFixedFit)) {
    for (std::size_t i = 0; i < ev.size(); ++i) {
      const bool passed = ev[i].t <= now;
      const bool latest = static_cast<int>(i) == selected;
      ImGui::PushID(static_cast<int>(i));
      if (!passed) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      if (ImGui::Selectable(time_text(tl, ev[i].t).c_str(), latest, ImGuiSelectableFlags_SpanAllColumns)) {
        pb.clock.seek(ev[i].t);
        pb.event_clicked = static_cast<int>(i);
      }
      if (latest && selected != pb.event_in_view) ImGui::SetScrollHereY(0.5f);  // clamped at the ends
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(ev[i].label_ko.c_str());
      if (!passed) ImGui::PopStyleColor();
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  ImGui::EndChild();
  pb.event_in_view = selected;
}

// ---- graphs

// Every step-th element of n, and the last one.
int thin_step(std::size_t n) {
  return std::max(1, static_cast<int>((n + kMaxGraphPoints - 1) / kMaxGraphPoints));
}
int thin_count(int n, int step) { return (n - 1) / step + 1 + ((n - 1) % step != 0 ? 1 : 0); }

struct AscentSeries {
  const sim::AscentSample* samples;
  int n, step;
  double t0;
  float sim::AscentSample::*field;
};

ImPlotPoint ascent_point(int idx, void* data) {
  const AscentSeries& s = *static_cast<const AscentSeries*>(data);
  const sim::AscentSample& a = s.samples[std::min(idx * s.step, s.n - 1)];
  return {a.t - s.t0, static_cast<double>(a.*s.field)};
}

struct DailySeries {
  const DailyMean* daily;
  int n, step;
  double DailyMean::*field;
  double days;  // the computed period [days]
};

// A daily mean at the middle of the computed part of its day, in days since the orbit's start.
ImPlotPoint daily_point(int idx, void* data) {
  const DailySeries& s = *static_cast<const DailySeries*>(data);
  const DailyMean& d = s.daily[std::min(idx * s.step, s.n - 1)];
  return {sim::daily_mean_x(d.day, s.days), d.*s.field};
}

// The playback time as a vertical line 2 px wide on every graph. Its centre is snapped to a
// pixel boundary: a line whose edges fall on pixel centres rasterises 1 px narrower (the font
// atlas that holds ImGui's line texture is point-filtered), whatever its weight.
void now_line(double x) {
  const ImVec2 p = ImPlot::PlotToPixels(x, ImPlot::GetPlotLimits().Y.Min);
  const double x_snapped = ImPlot::PixelsToPlot(std::round(p.x), p.y).x;
  ImPlotSpec spec;
  spec.LineColor = kNowLine;
  spec.LineWeight = 2.0f;
  ImPlot::PlotInfLines("##now", &x_snapped, 1, spec);
}

void ascent_graphs(const sim::MissionResult& r, const sim::Timeline& tl, double now, const ImVec2& size) {
  if (r.ascent.empty()) {
    ImGui::TextDisabled("상승 자료가 없습니다.");
    return;
  }
  struct Graph {
    const char* title;
    float sim::AscentSample::*field;
  };
  const int n = static_cast<int>(r.ascent.size()), step = thin_step(r.ascent.size());
  if (!ImPlot::BeginSubplots("##ascent_graphs", 1, 3, size, kSubplotFlags)) return;
  for (const Graph& g : {Graph{"고도 [km] (지표 기준)", &sim::AscentSample::alt_km}, Graph{"속도(관성) [m/s]", &sim::AscentSample::speed},
                         Graph{"동압 [kPa]", &sim::AscentSample::q_kpa}}) {
    if (!ImPlot::BeginPlot(g.title, {-1, 0}, kPlotFlags)) continue;
    ImPlot::SetupAxes("비행 시간 [s]", nullptr, ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
    AscentSeries s{r.ascent.data(), n, step, tl.t_launch, g.field};
    ImPlot::PlotLineG("##value", ascent_point, &s, thin_count(n, step));
    if (now <= tl.t_sep) now_line(now - tl.t_launch);
    ImPlot::EndPlot();
  }
  ImPlot::EndSubplots();
}

void orbit_graphs(const sim::MissionResult& r, const sim::Timeline& tl, double now, const ImVec2& size) {
  const std::vector<DailyMean>& daily = r.orbit.daily;
  if (daily.empty()) {
    ImGui::TextDisabled("일평균 자료가 아직 없습니다.");
    return;
  }
  struct Graph {
    const char* title;
    double DailyMean::*field;
  };
  const int n = static_cast<int>(daily.size()), step = thin_step(daily.size());
  // the whole computed period, also when it is shorter than a day or ends inside its last day
  const double days = std::max((tl.t_end - tl.t_sep) / c::DAY, static_cast<double>(daily.back().day));
  ImPlotSpec spec;
  if (n <= kMarkerPoints) spec.Marker = ImPlotMarker_Circle;
  if (!ImPlot::BeginSubplots("##orbit_graphs", 1, 2, size, kSubplotFlags)) return;
  for (const Graph& g : {Graph{"평균 고도 [km] (지표 기준, 일평균)", &DailyMean::mean_alt_km}, Graph{"F10.7 (일평균)", &DailyMean::f107}}) {
    if (!ImPlot::BeginPlot(g.title, {-1, 0}, kPlotFlags)) continue;
    ImPlot::SetupAxes(r.mode == sim::MissionMode::SatelliteOnly ? "계산 시작 후 일수" : "분리 후 일수", nullptr,
                      ImPlotAxisFlags_None, ImPlotAxisFlags_AutoFit);
    ImPlot::SetupAxisLimits(ImAxis_X1, -kPadX * days, (1 + kPadX) * days, ImPlotCond_Always);
    DailySeries s{daily.data(), n, step, g.field, (tl.t_end - tl.t_sep) / c::DAY};
    ImPlot::PlotLineG("##value", daily_point, &s, thin_count(n, step), spec);
    if (sim::phase_at(tl, now) == sim::Phase::Orbit) now_line((now - tl.t_sep) / c::DAY);
    ImPlot::EndPlot();
  }
  ImPlot::EndSubplots();
}

}  // namespace

std::string time_text(const sim::Timeline& tl, double t, bool orbit_format) {
  if (t <= tl.t_sep && !orbit_format) return text("T+ %.1f s", t - tl.t_launch);
  const long long s = static_cast<long long>(std::floor(std::max(0.0, t - tl.t_launch)));
  return text("T+ %lld일 %02lld:%02lld:%02lld", s / 86400, s / 3600 % 24, s / 60 % 60, s % 60);
}

void info_details(PlaybackState& pb, const sim::MissionResult& r, const sim::MissionInputs& in) {
  const sim::Timeline& tl = pb.clock.timeline();
  const double t = pb.clock.t();
  if (sim::phase_at(tl, t) == sim::Phase::Ascent) {
    ImGui::SeparatorText("비행");
    ascent_rows(r, t);
  } else {
    ImGui::SeparatorText("궤도");
    orbit_rows(r, t);
  }
  if (r.mode == sim::MissionMode::Launch && t >= tl.t_sep && !r.orbit.snapshots.empty()) {
    // no orbit after ground contact / a non-finite state; no target in the satellite-only mode
    ImGui::SeparatorText("투입 궤도와 목표");
    insertion_table(r.insertion, in);
  }
  ImGui::SeparatorText("사건");
  // 4 table rows and the child's padding; with less room left, the column scrolls instead
  const ImGuiStyle& style = ImGui::GetStyle();
  const float min_h = 4 * (ImGui::GetTextLineHeight() + 2 * style.CellPadding.y) + 2 * style.WindowPadding.y;
  event_list(pb, r, std::max(min_h, ImGui::GetContentRegionAvail().y));
}

void outcome_lines(AppState& app) {
  const sim::OutcomeText o = sim::outcome_text(app.result);
  ImGui::PushTextWrapPos(0.0f);
  if (o.success) ImGui::TextUnformatted(o.headline.c_str());
  else error_text(o.headline);
  for (const std::string& n : o.notes) ImGui::TextUnformatted(n.c_str());
  ImGui::PopTextWrapPos();
  if (ImGui::Button("결과 요약")) app.show_result = !app.show_result;
  ImGui::SameLine();
  if (ImGui::Button("결과 저장")) request_save(app);
  if (!app.save_message.empty()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("%s", app.save_message.c_str());
    ImGui::PopTextWrapPos();
  }
}

void result_summary_window(AppState& app) {
  if (!app.show_result) return;
  const ImGuiIO& io = ImGui::GetIO();
  ImGui::SetNextWindowSize({io.DisplaySize.x * 0.55f, io.DisplaySize.y * 0.6f}, ImGuiCond_Appearing);
  ImGui::SetNextWindowPos({io.DisplaySize.x * 0.5f, io.DisplaySize.y * 0.5f}, ImGuiCond_Appearing, {0.5f, 0.5f});
  ImGui::SetNextWindowBgAlpha(1.0f);
  if (ImGui::Begin("결과 요약", &app.show_result, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoCollapse)) {
    const sim::MissionResult& r = app.result;
    const sim::OutcomeText o = sim::outcome_text(r);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(o.headline.c_str());
    for (const std::string& n : o.notes) ImGui::TextUnformatted(n.c_str());
    ImGui::PopTextWrapPos();
    const std::vector<sim::SummaryRow> el = sim::element_rows(r);
    if (!el.empty()) {
      ImGui::SeparatorText("목표와 투입 궤도 (마지막 엔진 정지 순간의 2체 궤도)");
      if (begin_rows("##elements", {"목표", "투입", "차이", "판정"})) {
        ImGui::TableHeadersRow();
        for (const sim::SummaryRow& e : el) row({e.name, e.target, e.achieved, e.diff, e.verdict});
        ImGui::EndTable();
      }
      ImGui::TextDisabled("기준: 반장축 1 km, 이심률 0.001, 경사각 0.01°");
    }
    const bool launch = r.mode == sim::MissionMode::Launch;
    ImGui::SeparatorText(launch ? "추진제와 발사 전 계획" : "계산");
    if (begin_rows("##plan", {"##value"})) {
      for (const sim::ValueRow& v : sim::plan_rows(r)) row({v.name, v.value});
      if (launch) row({"외란", sim::disturbance_text(app.inputs.dist)});
      ImGui::EndTable();
    }
  }
  ImGui::End();
}

void graph_section(PlaybackState& pb, const sim::MissionResult& r) {
  GraphState& g = pb.graphs;
  const sim::Timeline& tl = pb.clock.timeline();
  // a capture for 결과 저장 draws without the current-time line (NaN: no line)
  const double now = g.capture ? std::numeric_limits<double>::quiet_NaN() : pb.clock.t();
  const sim::Phase phase = sim::phase_at(tl, pb.clock.t());
  if (!g.capture && phase != g.followed) g.shown = g.followed = phase;
  g.drawn = false;

  if (ImGui::ArrowButton("##graphs_open", g.open ? ImGuiDir_Down : ImGuiDir_Right)) g.open = !g.open;
  ImGui::SameLine();
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("그래프");
  if (!g.open) return;
  ImGui::SameLine(0, ImGui::GetFontSize() * 1.5f);
  if (r.ascent.empty()) {
    g.shown = sim::Phase::Orbit;  // satellite-only mode
  } else {
    if (ImGui::RadioButton("고도·속도·동압", g.shown == sim::Phase::Ascent)) g.shown = sim::Phase::Ascent;
    ImGui::SameLine();
  }
  if (ImGui::RadioButton("평균 고도·F10.7", g.shown == sim::Phase::Orbit)) g.shown = sim::Phase::Orbit;

  const ImVec2 avail = ImGui::GetContentRegionAvail();
  if (avail.x < 4 * ImGui::GetFontSize() || avail.y < 4 * ImGui::GetFontSize()) return;  // too small to read
  g.drawn = true;
  ImPlot::PushStyleVar(ImPlotStyleVar_FitPadding, ImVec2(kPadX, kPadY));
  if (g.shown == sim::Phase::Ascent) ascent_graphs(r, tl, now, avail);
  else orbit_graphs(r, tl, now, avail);
  ImPlot::PopStyleVar();
}

}  // namespace fts::app
