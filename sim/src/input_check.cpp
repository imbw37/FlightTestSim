#include "fts/sim/input_check.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <initializer_list>
#include <utility>

#include "fts/sim/app_logic.hpp"  // inclination_range_text
#include "fts/time_frames.hpp"    // day_of_year

namespace fts::sim {

namespace {
bool finite_all(std::initializer_list<double> xs) {
  return std::all_of(xs.begin(), xs.end(), [](double x) { return std::isfinite(x); });
}

// "40,000"
std::string km_text(double km) {
  char buf[32];
  const long n = std::lround(km);
  if (n >= 1000) std::snprintf(buf, sizeof buf, "%ld,%03ld", n / 1000, n % 1000);
  else std::snprintf(buf, sizeof buf, "%ld", n);
  return buf;
}
}  // namespace

std::string check_disturbances(const DisturbanceInputs& d) {
  char buf[160];
  if (d.misalign_on) {
    if (!finite_all({d.misalign_deg, d.misalign_az_deg})) return "추력 비정렬에 숫자가 아닌 값이 있습니다.";
    if (!(d.misalign_deg >= 0 && d.misalign_deg <= 0.40)) {
      std::snprintf(buf, sizeof buf, "추력 비정렬 %g°는 확인한 범위(0 ~ 0.40°) 밖입니다.", d.misalign_deg);
      return buf;
    }
  }
  if (d.sep_rate_on) {
    if (!finite_all({d.sep_pitch_dps, d.sep_yaw_dps})) return "분리 각속도에 숫자가 아닌 값이 있습니다.";
    for (const auto& [name, x] : {std::pair{"피치", d.sep_pitch_dps}, std::pair{"요", d.sep_yaw_dps}}) {
      if (!(std::fabs(x) <= 2.0)) {
        std::snprintf(buf, sizeof buf, "분리 각속도(%s) %g°/s는 확인한 범위(-2 ~ 2°/s) 밖입니다.", name, x);
        return buf;
      }
    }
  }
  if (d.gust != GustModel::None) {
    if (!finite_all({d.gust_size_m, d.gust_base_km, d.gust_dir_deg})) return "돌풍에 숫자가 아닌 값이 있습니다.";
    if (d.gust == GustModel::Model1997 && d.gust_size_m != 150 && d.gust_size_m != 300)
      return "1997 모형 돌풍의 반폭은 150 m나 300 m여야 합니다.";
    if (d.gust == GustModel::Classical && !(d.gust_size_m >= 60 && d.gust_size_m <= 300)) {
      std::snprintf(buf, sizeof buf, "고전 돌풍의 두께 %g m는 확인한 범위(60 ~ 300 m) 밖입니다.", d.gust_size_m);
      return buf;
    }
    if (!(d.gust_base_km >= 2 && d.gust_base_km <= 14)) {
      std::snprintf(buf, sizeof buf, "돌풍 바닥 고도 %g km는 확인한 범위(2 ~ 14 km) 밖입니다.", d.gust_base_km);
      return buf;
    }
  }
  return "";
}

namespace {
// The checks of both modes: date and time, satellite, period and solar values.
std::string check_common(const MissionInputs& in) {
  try {
    (void)day_of_year(in.month, in.day);
  } catch (const std::exception&) {
    return "날짜가 올바르지 않습니다.";
  }
  if (!(in.local_solar_hour >= 0 && in.local_solar_hour < 24)) return "지방 태양시는 0시 이상 24시 미만이어야 합니다.";
  if (!(in.drag_bc >= 0) || !(in.srp_bc >= 0)) return "위성의 항력·복사압 값은 0 이상이어야 합니다.";
  if (!(in.orbit_days > 0 && in.orbit_days <= 7305)) return "계산 기간은 0일보다 길고 7,305일 이하여야 합니다.";
  if (!(in.solar.f_min > 0 && in.solar.f_max >= in.solar.f_min && in.solar.ap >= 0))
    return "태양활동 값이 올바르지 않습니다 (F10.7 최저 > 0, 최고 ≥ 최저, Ap ≥ 0).";
  return {};
}

bool common_finite(const MissionInputs& in) {
  return finite_all({in.local_solar_hour, in.drag_bc, in.srp_bc, in.orbit_days, in.solar.f_min, in.solar.f_max,
                     in.solar.phase0, in.solar.ap});
}

// Satellite-only mode: the orbit elements (the limits of fts_orbit's scenario reader).
std::string check_satellite_only(const MissionInputs& in) {
  const SatelliteOrbitInputs& o = in.sat;
  if (!common_finite(in) ||
      !finite_all({o.perigee_km, o.apogee_km, o.incl_deg, o.raan_deg, o.argp_deg, o.mean_anomaly_deg}))
    return "입력값에 숫자가 아닌 값이 있습니다.";
  if (!(o.perigee_km >= 120)) return "근지점 고도는 120 km 이상이어야 합니다.";
  if (!(o.apogee_km >= o.perigee_km)) return "원지점 고도는 근지점 고도보다 낮을 수 없습니다.";
  if (!(o.incl_deg >= 0 && o.incl_deg <= 180)) return "경사각은 0° 이상 180° 이하여야 합니다.";
  return check_common(in);
}
}  // namespace

std::string check_mission_inputs(const MissionInputs& in) {
  if (in.mode == MissionMode::SatelliteOnly) return check_satellite_only(in);
  if (!common_finite(in) ||
      !finite_all({in.payload_kg, in.site_lat_deg, in.site_lon_deg, in.alt_km, in.perigee_km, in.apogee_km, in.incl_deg}))
    return "입력값에 숫자가 아닌 값이 있습니다.";
  if (!(in.payload_kg > 0)) return "탑재 질량은 0보다 커야 합니다.";
  if (!(std::fabs(in.site_lat_deg) < 90)) return "발사장 위도는 -90°와 90° 사이여야 합니다.";
  const double lat = std::fabs(in.site_lat_deg);
  if (in.incl_deg < lat || in.incl_deg > 180 - lat) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "경사각 %g°는 위도 %g°에서 갈 수 없습니다 (갈 수 있는 범위: %s).", in.incl_deg,
                  in.site_lat_deg, inclination_range_text(in.site_lat_deg).c_str());
    return buf;
  }
  if (in.kind == TargetKind::Circular) {
    if (!(in.alt_km > 0)) return "목표 고도는 0보다 커야 합니다.";
  } else {
    if (!(in.perigee_km > 0)) return "목표 근지점 고도는 0보다 커야 합니다.";
    if (!(in.apogee_km >= in.perigee_km)) return "목표 원지점 고도는 근지점 고도보다 낮을 수 없습니다.";
  }
  return check_common(in);
}

std::string validate_inputs(const MissionInputs& in) {
  if (std::string e = check_mission_inputs(in); !e.empty()) return e;
  if (in.mode == MissionMode::SatelliteOnly) return {};  // no rocket: no disturbances, no target limits
  if (std::string e = check_disturbances(in.dist); !e.empty()) return e;
  const std::string range = km_text(kTargetAltitudeMinKm) + " ~ " + km_text(kTargetAltitudeMaxKm) + " km";
  char buf[256];
  if (in.kind == TargetKind::Circular) {
    if (in.alt_km < kTargetAltitudeMinKm || in.alt_km > kTargetAltitudeMaxKm) {
      std::snprintf(buf, sizeof buf, "목표 고도 %g km는 입력 범위(%s) 밖입니다.", in.alt_km, range.c_str());
      return buf;
    }
  } else {
    if (in.perigee_km < kTargetAltitudeMinKm) {
      std::snprintf(buf, sizeof buf, "목표 근지점 고도 %g km는 입력 범위(%s) 밖입니다.", in.perigee_km, range.c_str());
      return buf;
    }
    if (in.apogee_km > kTargetAltitudeMaxKm) {
      std::snprintf(buf, sizeof buf, "목표 원지점 고도 %g km는 입력 범위(%s) 밖입니다.", in.apogee_km, range.c_str());
      return buf;
    }
  }
  return {};
}

std::string target_range_text() {
  return "목표 고도 입력 범위: " + km_text(kTargetAltitudeMinKm) + " ~ " + km_text(kTargetAltitudeMaxKm) +
         " km. 갈 수 있는지는 발사 전 계획이 판정합니다.";
}

}  // namespace fts::sim
