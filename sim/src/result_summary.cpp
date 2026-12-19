#include "fts/sim/result_summary.hpp"

#include <cmath>
#include <cstdarg>
#include <cstdio>

namespace fts::sim {

namespace {
constexpr double kDay = 86400.0;

std::string fmt(const char* f, ...) {
  char buf[512];
  va_list args;
  va_start(args, f);
  std::vsnprintf(buf, sizeof buf, f, args);
  va_end(args);
  return buf;
}

std::string km(double x) {
  if (std::isinf(x) && x > 0) return "∞ (탈출 궤도)";
  if (!std::isfinite(x)) return "—";
  return fmt("%.3f km", x);
}

// A signed difference with `digits` decimals and a unit. A value that rounds to zero at that
// precision is shown as plain zero ("0.000 m"), not as "-0.000 m" or "+0.000 m".
std::string signed_diff(double x, int digits, const char* unit) {
  std::string s = fmt("%+.*f", digits, x);
  if (s.find_first_not_of("+-0.") == std::string::npos) s = fmt("%.*f", digits, 0.0);
  return s + unit;
}

const char* verdict(bool ok) { return ok ? "기준 안" : "기준 밖"; }
}  // namespace

OutcomeText outcome_text(const MissionResult& r) {
  OutcomeText o;
  const InsertionSummary& s = r.insertion;
  if (!r.error_ko.empty()) {  // invalid inputs, missing data, a failed plan, a computation error
    o.headline = r.error_ko;
    return o;
  }
  if (r.cancelled && r.orbit.snapshots.empty()) {
    o.headline = "계산을 취소했습니다.";
    return o;
  }
  if (r.mode == MissionMode::SatelliteOnly) {
    o.success = true;
    o.headline = "입력한 궤도에서 위성의 궤도를 계산했습니다.";
    if (r.orbit.reentered) o.notes.push_back(fmt("위성은 계산 시작 후 %.1f일에 재진입했습니다.", r.orbit.end_time / kDay));
    if (r.orbit.cancelled) o.notes.push_back("궤도 계산을 도중에 취소한 결과입니다.");
    return o;
  }
  switch (s.outcome) {
    case GuidanceOutcome::Reached:
      o.success = s.target_met;
      o.headline = s.target_met ? "목표 궤도에 도달했습니다. 반장축·이심률·경사각이 모두 기준 안입니다."
                                : "유도는 목표 조건에서 엔진을 껐지만 투입 궤도가 기준 밖입니다.";
      break;
    case GuidanceOutcome::PropellantDepleted:
      o.headline = fmt("목표 미달: 마지막 단의 연료가 떨어져 엔진이 꺼졌습니다. 그때의 궤도는 근지점 %s, 원지점 %s입니다.",
                       km(s.perigee_km).c_str(), km(s.apogee_km).c_str());
      break;
    case GuidanceOutcome::GuidanceFailed:
      o.headline = "목표 미달: 유도가 실패했습니다 (" + s.failure_ko + ").";
      break;
    case GuidanceOutcome::GroundContact:
      o.headline = "비행 실패: 로켓이 지면에 닿아 계산을 멈췄습니다. 궤도 계산은 하지 않았습니다.";
      break;
    case GuidanceOutcome::NotFinite:
      o.headline = "계산 중단: 상승 계산의 상태값이 발산해 멈췄습니다. 궤도 계산은 하지 않았습니다.";
      break;
    case GuidanceOutcome::Cancelled:
      o.headline = "계산을 취소했습니다.";
      break;
    case GuidanceOutcome::Unfinished:
      o.headline = "목표 미달: 유도가 끝나지 못한 채 비행이 끝났습니다.";
      break;
  }
  if (!s.last_stage_ignited && s.n_stages > 1) {
    o.notes.push_back(s.outcome == GuidanceOutcome::Reached
                          ? fmt("%d단은 점화하지 않았습니다(아래 단에서 목표 도달).", s.n_stages)
                          : fmt("%d단은 점화하지 않았습니다.", s.n_stages));
  }
  if (r.plan.shortage)
    o.notes.push_back(fmt("발사 전 계획이 연료 부족(%.1f kg)을 예측했습니다. 비행은 연료가 다할 때까지 했습니다.",
                          -r.plan.remaining_kg));
  if (r.orbit.reentered)
    o.notes.push_back(fmt("위성은 분리 후 %.1f일에 재진입했습니다.", (r.orbit.end_time - s.sep_time) / kDay));
  if (r.orbit.cancelled) o.notes.push_back("궤도 계산을 도중에 취소한 결과입니다.");
  return o;
}

std::vector<SummaryRow> element_rows(const MissionResult& r) {
  const InsertionSummary& s = r.insertion;
  if (r.mode == MissionMode::SatelliteOnly || !has_orbit_state(s.outcome)) return {};
  return {
      {"반장축", km(s.target_a_km), km(s.a_km), signed_diff(s.da_m, 3, " m"), verdict(s.a_ok)},
      {"이심률", fmt("%.6f", s.target_e), fmt("%.6f", s.e), signed_diff(s.de, 6, ""), verdict(s.e_ok)},
      {"경사각", fmt("%.4f°", s.target_incl_deg), fmt("%.4f°", s.incl_deg), signed_diff(s.di_deg, 5, "°"), verdict(s.i_ok)},
      {"근지점 고도(적도 반지름 기준)", km(s.target_perigee_km), km(s.perigee_km) + below_surface_note(s.perigee_km), "", ""},
      {"원지점 고도(적도 반지름 기준)", km(s.target_apogee_km), km(s.apogee_km), "", ""},
  };
}

std::vector<ValueRow> plan_rows(const MissionResult& r) {
  const InsertionSummary& s = r.insertion;
  const PlanSummary& p = r.plan;
  std::vector<ValueRow> v;
  if (r.mode == MissionMode::SatelliteOnly) {
    v.push_back({"계산 시간", fmt("궤도 %.1f s", r.orbit_cpu_s)});
    return v;
  }
  if (has_orbit_state(s.outcome)) {
    v.push_back({"남은 추진제(마지막 단)", fmt("%.1f kg", s.remaining_last_kg)});
    v.push_back({"남은 추진제(정지한 단과 그 위 단 합계)", fmt("%.1f kg", s.remaining_kg)});
  }
  if (p.ok) {
    v.push_back({"발사 방위각(지구 기준)", fmt("%.3f°", p.azimuth_deg)});
    v.push_back({"기울이기 각", fmt("%.4f°", p.kick_deg)});
    v.push_back(p.shortage ? ValueRow{"계획의 예측", fmt("연료 부족 %.1f kg", -p.remaining_kg)}
                           : ValueRow{"계획의 예측 남은 추진제", fmt("%.1f kg", p.remaining_kg)});
  }
  v.push_back({"계획 비행 수", fmt("%d회", p.flights)});
  v.push_back({"계산 시간", fmt("계획 %.1f s · 비행 %.1f s · 궤도 %.1f s", p.seconds, r.flight_cpu_s, r.orbit_cpu_s)});
  return v;
}

std::string disturbance_text(const DisturbanceInputs& d) {
  std::vector<std::string> parts;
  if (d.misalign_on) parts.push_back(fmt("추력 비정렬 %g°(방위 %g°)", d.misalign_deg, d.misalign_az_deg));
  if (d.sep_rate_on) parts.push_back(fmt("분리 각속도 피치 %g°/s, 요 %g°/s", d.sep_pitch_dps, d.sep_yaw_dps));
  if (d.gust == GustModel::Classical)
    parts.push_back(fmt("돌풍 고전 모형 두께 %g m, 바닥 %g km, 방향 %g°", d.gust_size_m, d.gust_base_km, d.gust_dir_deg));
  else if (d.gust == GustModel::Model1997)
    parts.push_back(fmt("돌풍 1997 모형 반폭 %g m, 바닥 %g km, 방향 %g°", d.gust_size_m, d.gust_base_km, d.gust_dir_deg));
  if (parts.empty()) return "꺼짐";
  std::string s;
  for (const std::string& p : parts) s += (s.empty() ? "" : " · ") + p;
  return s;
}

std::string below_surface_note(double perigee_km) {
  return perigee_km < 0 ? " (지표 아래: 궤도가 지구와 만남)" : "";
}

}  // namespace fts::sim
