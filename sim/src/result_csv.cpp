#include "fts/sim/result_csv.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <system_error>

#include "fts/sim/app_logic.hpp"  // path_utf8
#include "fts/sim/result_summary.hpp"

namespace fts::sim {

namespace {

std::string g17(double x) {
  char b[40];
  std::snprintf(b, sizeof b, "%.17g", x);
  return b;
}

std::string num(const char* f, double x) {
  char b[64];
  std::snprintf(b, sizeof b, f, x);
  return b;
}

// A value that may be missing (NaN): an empty cell then.
std::string num_or_empty(const char* f, double x) { return std::isnan(x) ? std::string() : num(f, x); }

// A text field, quoted (commas and quotes inside are kept).
std::string text(const std::string& s) {
  std::string q = "\"";
  for (char c : s) q += c == '"' ? std::string("\"\"") : std::string(1, c);
  return q + "\"";
}

class Csv {
 public:
  explicit Csv(const std::filesystem::path& file) : out_(file, std::ios::binary) {
    out_ << "\xEF\xBB\xBF";  // UTF-8 byte-order mark (spreadsheet programs read the Korean text)
  }
  void row(std::initializer_list<std::string> cells) {
    bool first = true;
    for (const std::string& c : cells) {
      if (!first) out_ << ',';
      out_ << c;
      first = false;
    }
    out_ << "\r\n";
  }
  bool ok() {
    out_.flush();
    return static_cast<bool>(out_);
  }

 private:
  std::ofstream out_;
};

const char* outcome_name(GuidanceOutcome o) {
  switch (o) {
    case GuidanceOutcome::Reached: return "도달";
    case GuidanceOutcome::PropellantDepleted: return "연료 소진";
    case GuidanceOutcome::GuidanceFailed: return "유도 실패";
    case GuidanceOutcome::GroundContact: return "지면 충돌";
    case GuidanceOutcome::NotFinite: return "계산 중단(상태값 이상)";
    case GuidanceOutcome::Cancelled: return "취소";
    case GuidanceOutcome::Unfinished: return "유도 미완료";
  }
  return "";
}

// The satellite, solar and period inputs (both modes).
template <class Row>
void satellite_rows(const Row& v, const MissionInputs& in) {
  v("위성 항력계수×면적÷질량", g17(in.drag_bc), "m²/kg");
  v("위성 복사압 계수×면적÷질량", g17(in.srp_bc), "m²/kg");
  v("F10.7 최저", g17(in.solar.f_min), "");
  v("F10.7 최고", g17(in.solar.f_max), "");
  v("Ap", g17(in.solar.ap), "");
  v("태양 주기 시작 위치", g17(in.solar.phase0), "");
  v("궤도 계산 기간", g17(in.orbit_days), "일");
}

bool write_summary(const std::filesystem::path& file, const MissionResult& r, const MissionInputs& in) {
  Csv c(file);
  c.row({"항목", "값", "단위"});
  auto v = [&](const char* name, const std::string& value, const char* unit) { c.row({text(name), value, text(unit)}); };
  // inputs
  if (in.mode == MissionMode::SatelliteOnly) {
    const SatelliteOrbitInputs& o = in.sat;
    v("계산 모드", text("위성만 계산"), "");
    v("시작 날짜(월)", std::to_string(in.month), "");
    v("시작 날짜(일)", std::to_string(in.day), "");
    v("그리니치 기준 지방 태양시", g17(in.local_solar_hour), "시");
    v("근지점 고도(적도 반지름 기준)", g17(o.perigee_km), "km");
    v("원지점 고도(적도 반지름 기준)", g17(o.apogee_km), "km");
    v("경사각", g17(o.incl_deg), "°");
    v("승교점 적경", g17(o.raan_deg), "°");
    v("근지점 인수", g17(o.argp_deg), "°");
    v("평균 근점 이각", g17(o.mean_anomaly_deg), "°");
    satellite_rows(v, in);
    const OutcomeText o_text = outcome_text(r);
    v("결과", text(o_text.headline), "");
    for (const std::string& n : o_text.notes) v("결과(덧붙임)", text(n), "");
    v("궤도 계산 시간", num("%.3f", r.orbit_cpu_s), "s");
    v("재진입", text(r.orbit.reentered ? "예" : "아니오"), "");
    if (r.orbit.reentered) v("재진입 시각", g17(r.orbit.end_time), "s");
    return c.ok();
  }
  v("계산 모드", text("로켓 발사"), "");
  v("로켓", text(in.rocket == RocketId::A ? "예시 로켓 A" : "예시 로켓 B"), "");
  v("탑재 질량", g17(in.payload_kg), "kg");
  v("발사장 위도", g17(in.site_lat_deg), "°");
  v("발사장 경도", g17(in.site_lon_deg), "°");
  v("발사 날짜(월)", std::to_string(in.month), "");
  v("발사 날짜(일)", std::to_string(in.day), "");
  v("지방 태양시", g17(in.local_solar_hour), "시");
  v("목표 종류", text(in.kind == TargetKind::Circular ? "원궤도" : "타원"), "");
  if (in.kind == TargetKind::Circular) {
    v("목표 고도(적도 반지름 기준)", g17(in.alt_km), "km");
  } else {
    v("목표 근지점 고도(적도 반지름 기준)", g17(in.perigee_km), "km");
    v("목표 원지점 고도(적도 반지름 기준)", g17(in.apogee_km), "km");
  }
  v("목표 경사각", g17(in.incl_deg), "°");
  v("발사 방향 해", text(in.launch == LaunchSolution::North ? "북쪽" : "남쪽"), "");
  v("외란", text(disturbance_text(in.dist)), "");
  satellite_rows(v, in);
  // results
  const OutcomeText o = outcome_text(r);
  v("결과", text(o.headline), "");
  for (const std::string& n : o.notes) v("결과(덧붙임)", text(n), "");
  const InsertionSummary& s = r.insertion;
  v("상승 결과", text(outcome_name(s.outcome)), "");
  v("분리(마지막 엔진 정지) 시각", g17(s.sep_time), "s");
  if (has_orbit_state(s.outcome)) {
    v("반장축 목표", g17(s.target_a_km), "km");
    v("반장축", g17(s.a_km), "km");
    v("반장축 차이", g17(s.da_m), "m");
    v("반장축 판정(1 km)", text(s.a_ok ? "기준 안" : "기준 밖"), "");
    v("이심률 목표", g17(s.target_e), "");
    v("이심률", g17(s.e), "");
    v("이심률 차이", g17(s.de), "");
    v("이심률 판정(0.001)", text(s.e_ok ? "기준 안" : "기준 밖"), "");
    v("경사각 목표", g17(s.target_incl_deg), "°");
    v("경사각", g17(s.incl_deg), "°");
    v("경사각 차이", g17(s.di_deg), "°");
    v("경사각 판정(0.01°)", text(s.i_ok ? "기준 안" : "기준 밖"), "");
    v("근지점 고도(적도 반지름 기준)", g17(s.perigee_km), "km");
    v("원지점 고도(적도 반지름 기준)", g17(s.apogee_km), "km");
    v("남은 추진제(마지막 단)", g17(s.remaining_last_kg), "kg");
    v("남은 추진제(정지한 단과 그 위 단 합계)", g17(s.remaining_kg), "kg");
    for (int k = 0; k < 3; ++k) {
      const double x = k == 0 ? s.r.x : k == 1 ? s.r.y : s.r.z;
      v(k == 0 ? "분리 위치 x(관성)" : k == 1 ? "분리 위치 y(관성)" : "분리 위치 z(관성)", g17(x), "m");
    }
    for (int k = 0; k < 3; ++k) {
      const double x = k == 0 ? s.v.x : k == 1 ? s.v.y : s.v.z;
      v(k == 0 ? "분리 속도 vx(관성)" : k == 1 ? "분리 속도 vy(관성)" : "분리 속도 vz(관성)", g17(x), "m/s");
    }
  }
  const PlanSummary& p = r.plan;
  v("계획 성공", text(p.ok ? "예" : "아니오"), "");
  v("계획의 연료 부족 예측", text(p.shortage ? "예" : "아니오"), "");
  v("발사 방위각(지구 기준)", g17(p.azimuth_deg), "°");
  v("기울이기 각", g17(p.kick_deg), "°");
  v("계획의 예측 남은 추진제", g17(p.remaining_kg), "kg");
  v("계획 비행 수", std::to_string(p.flights), "회");
  v("계획 계산 시간", num("%.3f", p.seconds), "s");
  v("비행 계산 시간", num("%.3f", r.flight_cpu_s), "s");
  v("궤도 계산 시간", num("%.3f", r.orbit_cpu_s), "s");
  v("재진입", text(r.orbit.reentered ? "예" : "아니오"), "");
  if (r.orbit.reentered) v("재진입 시각", g17(r.orbit.end_time), "s");
  return c.ok();
}

bool write_events(const std::filesystem::path& file, const MissionResult& r) {
  Csv c(file);
  c.row({"시각 [s]", "사건"});
  for (const MissionEvent& e : r.events) c.row({num("%.3f", e.t), text(e.label_ko)});
  return c.ok();
}

bool write_ascent(const std::filesystem::path& file, const MissionResult& r) {
  Csv c(file);
  c.row({"시각 [s]", "위치 x [m]", "위치 y [m]", "위치 z [m]", "속도 vx [m/s]", "속도 vy [m/s]", "속도 vz [m/s]",
         "자세 qw", "자세 qx", "자세 qy", "자세 qz", "고도(지표 기준) [km]", "관성 속도 [m/s]", "마하",
         "동압 [kPa]", "추력 가속도 [g]", "받음각 [°]", "짐벌각 [°]", "남은 추진제(아래 단) [kg]", "아래 단"});
  for (const AscentSample& a : r.ascent)
    c.row({g17(a.t), g17(a.r.x), g17(a.r.y), g17(a.r.z), g17(a.v.x), g17(a.v.y), g17(a.v.z), g17(a.q.w),
           g17(a.q.x), g17(a.q.y), g17(a.q.z), num("%.4f", a.alt_km), num("%.2f", a.speed), num("%.4f", a.mach),
           num("%.4f", a.q_kpa), num("%.4f", a.accel_g), num_or_empty("%.4f", a.alpha_deg), num("%.4f", a.gimbal_deg),
           num("%.3f", a.prop_kg), std::to_string(a.stage + 1)});
  return c.ok();
}

bool write_orbit(const std::filesystem::path& file, const MissionResult& r) {
  Csv c(file);
  c.row({"시각 [s]", "위치 x [m]", "위치 y [m]", "위치 z [m]", "속도 vx [m/s]", "속도 vy [m/s]", "속도 vz [m/s]"});
  for (const Snapshot& s : r.orbit.snapshots)
    c.row({g17(s.t), g17(s.s.r.x), g17(s.s.r.y), g17(s.s.r.z), g17(s.s.v.x), g17(s.s.v.y), g17(s.s.v.z)});
  return c.ok();
}

bool write_daily(const std::filesystem::path& file, const MissionResult& r) {
  Csv c(file);
  c.row({"일", "평균 고도(지표 기준) [km]", "근지점 고도(적도 반지름 기준) [km]", "원지점 고도(적도 반지름 기준) [km]",
         "반장축 [km]", "이심률", "경사각 [°]", "승교점 적경 [°]", "F10.7"});
  for (const DailyMean& d : r.orbit.daily) {
    // DailyMean::raan_deg is unwrapped (continuous over the days); the file gives it in [0, 360)
    const double raan = d.raan_deg - 360.0 * std::floor(d.raan_deg / 360.0);
    c.row({std::to_string(d.day), num("%.4f", d.mean_alt_km), num("%.4f", d.perigee_alt_km),
           num("%.4f", d.apogee_alt_km), num("%.4f", d.a_km), num("%.8f", d.e), num("%.6f", d.i_deg),
           num("%.6f", raan), num("%.2f", d.f107)});
  }
  return c.ok();
}

}  // namespace

std::string write_result_csv(const MissionResult& r, const MissionInputs& in, const std::filesystem::path& dir) {
  std::error_code ec;
  std::filesystem::create_directories(dir, ec);
  if (ec || !std::filesystem::is_directory(dir, ec)) return "결과 폴더를 만들지 못했습니다: " + path_utf8(dir);
  const bool ok = write_summary(dir / kCsvSummary, r, in) && write_events(dir / kCsvEvents, r) &&
                  (r.mode == MissionMode::SatelliteOnly || write_ascent(dir / kCsvAscent, r)) &&
                  write_orbit(dir / kCsvOrbit, r) &&
                  write_daily(dir / kCsvDaily, r);
  return ok ? std::string() : "결과 파일을 쓰지 못했습니다: " + path_utf8(dir);
}

std::vector<GraphImage> graph_images(const MissionResult& r) {
  std::vector<GraphImage> g;
  if (!r.ascent.empty()) g.push_back({Phase::Ascent, kPngGraphsAscent});
  if (!r.orbit.snapshots.empty()) g.push_back({Phase::Orbit, kPngGraphsOrbit});
  return g;
}

std::string result_folder_name(int year, int month, int day, int hour, int minute, int second) {
  char b[64];
  std::snprintf(b, sizeof b, "result_%04d%02d%02d_%02d%02d%02d", year, month, day, hour, minute, second);
  return b;
}

}  // namespace fts::sim
