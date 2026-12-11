#include "fts/sim/ranges.hpp"

#include <cmath>
#include <cstdio>
#include <iterator>
#include <span>

#include "fts/sim/mission.hpp"

namespace fts::sim {

namespace {

struct RangeRow {
  RocketId rocket;
  double payload_kg, alt_min_km, alt_max_km, apo_min_km, apo_max_km;
};

// Rows per rocket in increasing payload order (generated, see the file's comment).
constexpr RangeRow kRows[] = {
#include "ranges_table.inc"
};

constexpr double kMinPerigeeKm = 150.0;  // elliptical target perigee (plan Task 5)

std::span<const RangeRow> rows_of(RocketId rocket) {
  const RangeRow* first = std::begin(kRows);
  while (first != std::end(kRows) && first->rocket != rocket) ++first;
  const RangeRow* last = first;
  while (last != std::end(kRows) && last->rocket == rocket) ++last;
  return {first, last};
}

// The row interpolated linearly at the payload; nullopt outside the grid or for NaN.
std::optional<RangeRow> interpolate(RocketId rocket, double payload_kg) {
  const std::span<const RangeRow> rows = rows_of(rocket);
  if (rows.empty() || !(payload_kg >= rows.front().payload_kg && payload_kg <= rows.back().payload_kg))
    return std::nullopt;
  size_t i = 0;
  while (i + 2 < rows.size() && payload_kg > rows[i + 1].payload_kg) ++i;
  if (rows.size() == 1) return rows[0];
  const RangeRow& a = rows[i];
  const RangeRow& b = rows[i + 1];
  const double f = (payload_kg - a.payload_kg) / (b.payload_kg - a.payload_kg);
  auto lerp = [f](double x, double y) { return x + f * (y - x); };
  return RangeRow{rocket,
                  payload_kg,
                  lerp(a.alt_min_km, b.alt_min_km),
                  lerp(a.alt_max_km, b.alt_max_km),
                  lerp(a.apo_min_km, b.apo_min_km),
                  lerp(a.apo_max_km, b.apo_max_km)};
}

// Integer with thousands separators ("35,786").
std::string number(double x) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.0f", std::fabs(x));
  std::string s = buf;
  for (size_t i = s.size(); i > 3; i -= 3) s.insert(i - 3, ",");
  return (x < 0 && s != "0" ? "-" : "") + s;
}

// A range as shown to the user: the bounds rounded inwards, so that every shown value passes.
std::string shown_range(double lo, double hi) { return number(std::ceil(lo)) + " ~ " + number(std::floor(hi)); }

const char* rocket_name(RocketId rocket) { return rocket == RocketId::A ? "A" : "B"; }

bool empty_shown(double lo, double hi) { return !(std::ceil(lo) <= std::floor(hi)); }

// What to suggest when the chosen kind of target has an empty range: the other kind when its
// range is not empty, a lighter payload when the lightest grid payload has a range of this kind.
std::string hint(RocketId rocket, bool circular, const TargetRange& c, const ApogeeRange& e) {
  const RangeRow& lightest = rows_of(rocket).front();
  const bool lighter = circular ? !empty_shown(lightest.alt_min_km, lightest.alt_max_km)
                                : !empty_shown(lightest.apo_min_km, lightest.apo_max_km);
  const bool other = circular ? !empty_shown(e.apo_min_km, e.apo_max_km) : !empty_shown(c.alt_min_km, c.alt_max_km);
  const char* other_kind = circular ? "타원 목표" : "원궤도 목표";
  if (lighter && other) return std::string(" 탑재 질량을 줄이거나 ") + other_kind + "를 고르십시오.";
  if (lighter) return " 탑재 질량을 줄이십시오.";
  if (other) return std::string(" ") + other_kind + "를 고르십시오.";
  return {};
}

}  // namespace

std::optional<TargetRange> circular_range(RocketId rocket, double payload_kg) {
  const std::optional<RangeRow> r = interpolate(rocket, payload_kg);
  if (!r) return std::nullopt;
  const std::span<const RangeRow> rows = rows_of(rocket);
  return TargetRange{rows.front().payload_kg, rows.back().payload_kg, r->alt_min_km, r->alt_max_km};
}

std::optional<ApogeeRange> apogee_range(RocketId rocket, double payload_kg) {
  const std::optional<RangeRow> r = interpolate(rocket, payload_kg);
  if (!r) return std::nullopt;
  return ApogeeRange{r->apo_min_km, r->apo_max_km};
}

std::string validate_inputs(const MissionInputs& in) {
  std::string why = check_mission_inputs(in);
  if (!why.empty()) return why;
  const char* name = rocket_name(in.rocket);
  const std::optional<TargetRange> c = circular_range(in.rocket, in.payload_kg);
  const std::optional<ApogeeRange> e = apogee_range(in.rocket, in.payload_kg);
  if (!c || !e) {
    const std::span<const RangeRow> rows = rows_of(in.rocket);
    return "탑재 질량 " + number(in.payload_kg) + " kg은 예시 로켓 " + name + "의 범위(" +
           number(rows.front().payload_kg) + " ~ " + number(rows.back().payload_kg) +
           " kg) 밖입니다. 임시 유도의 목표 범위를 잰 탑재 질량만 쓸 수 있습니다.";
  }
  const std::string with = std::string("예시 로켓 ") + name + ", 탑재 " + number(in.payload_kg) + " kg";
  if (in.kind == TargetKind::Circular) {
    if (empty_shown(c->alt_min_km, c->alt_max_km))
      return with + "으로는 원궤도 목표에 갈 수 없습니다(추정)." + hint(in.rocket, true, *c, *e);
    if (in.alt_km < c->alt_min_km || in.alt_km > c->alt_max_km)
      return "목표 고도 " + number(in.alt_km) + " km는 " + with + "으로 갈 수 있는 원궤도 고도(추정 " +
             shown_range(c->alt_min_km, c->alt_max_km) + " km) 밖입니다.";
    return {};
  }
  if (!(in.perigee_km < in.apogee_km)) return "근지점 고도는 원지점 고도보다 낮아야 합니다.";
  if (in.perigee_km < kMinPerigeeKm) return "근지점 고도는 150 km 이상이어야 합니다.";
  if (empty_shown(e->apo_min_km, e->apo_max_km))
    return with + "으로는 타원 목표에 갈 수 없습니다(추정)." + hint(in.rocket, false, *c, *e);
  if (in.apogee_km < e->apo_min_km || in.apogee_km > e->apo_max_km)
    return "목표 원지점 고도 " + number(in.apogee_km) + " km는 " + with + "으로 갈 수 있는 원지점 고도(추정 " +
           shown_range(e->apo_min_km, e->apo_max_km) + " km) 밖입니다.";
  return {};
}

}  // namespace fts::sim
