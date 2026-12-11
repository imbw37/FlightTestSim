#include "fts/sim/ranges.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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

// x with `decimals` decimals (0..6) and thousands separators ("35,786"). From 1e15 on, %g
// (no truncation: 1e300 prints as "1e+300").
std::string fixed(double x, int decimals) {
  char buf[64];  // below 1e15: at most 15 digits, 4 separators, '.', 6 decimals
  if (!(std::fabs(x) < 1e15)) {
    std::snprintf(buf, sizeof buf, "%g", x);
    return buf;
  }
  std::snprintf(buf, sizeof buf, "%.*f", decimals, std::fabs(x));
  std::string s = buf;
  const size_t dot = s.find('.');
  for (size_t i = dot == std::string::npos ? s.size() : dot; i > 3; i -= 3) s.insert(i - 3, ",");
  const bool nonzero = s.find_first_of("123456789") != std::string::npos;
  return (x < 0 && nonzero ? "-" : "") + s;
}

double parse(std::string s) {
  s.erase(std::remove(s.begin(), s.end(), ','), s.end());
  return std::strtod(s.c_str(), nullptr);
}

// Whole number (the shown bounds, grid payloads).
std::string number(double x) { return fixed(x, 0); }

// A value as entered: the fewest decimals (up to 6) that give it back.
std::string value(double x) {
  for (int d = 0; d < 6; ++d) {
    const std::string s = fixed(x, d);
    if (std::fabs(parse(s) - x) <= 1e-9 * std::max(1.0, std::fabs(x))) return s;
  }
  return fixed(x, 6);
}

// A rejected value next to the shown range [lo, hi]: the fewest decimals that keep it outside,
// so that it never reads as inside (914.4 against 281 ~ 914, not "914").
std::string outside(double x, double lo, double hi) {
  for (int d = 0; d <= 6; ++d) {
    const std::string s = fixed(x, d);
    const double p = parse(s);
    if (p < lo || p > hi) return s;
  }
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.17g", x);
  return buf;
}

std::string shown(double lo, double hi) { return number(lo) + " ~ " + number(hi); }

const char* rocket_name(RocketId rocket) { return rocket == RocketId::A ? "A" : "B"; }

TargetRange circular_of(const RangeRow& r, double payload_min, double payload_max) {
  return {payload_min, payload_max, r.alt_min_km, r.alt_max_km};
}
ApogeeRange apogee_of(const RangeRow& r) { return {r.apo_min_km, r.apo_max_km}; }

// What to suggest when the chosen kind of target has an empty range: the other kind when its
// range is not empty, a lighter payload when the lightest grid payload has a range of this kind.
std::string hint(RocketId rocket, bool circular, const TargetRange& c, const ApogeeRange& e) {
  const RangeRow& lightest = rows_of(rocket).front();
  const bool lighter = circular ? !circular_of(lightest, 0, 0).empty() : !apogee_of(lightest).empty();
  const bool other = circular ? !e.empty() : !c.empty();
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
  return circular_of(*r, rows.front().payload_kg, rows.back().payload_kg);
}

std::optional<ApogeeRange> apogee_range(RocketId rocket, double payload_kg) {
  const std::optional<RangeRow> r = interpolate(rocket, payload_kg);
  if (!r) return std::nullopt;
  return apogee_of(*r);
}

std::string validate_inputs(const MissionInputs& in) {
  std::string why = check_mission_inputs(in);
  if (!why.empty()) return why;
  const char* name = rocket_name(in.rocket);
  const std::optional<TargetRange> c = circular_range(in.rocket, in.payload_kg);
  const std::optional<ApogeeRange> e = apogee_range(in.rocket, in.payload_kg);
  if (!c || !e) {
    const std::span<const RangeRow> rows = rows_of(in.rocket);
    const double lo = rows.front().payload_kg, hi = rows.back().payload_kg;
    return "탑재 질량 " + outside(in.payload_kg, lo, hi) + " kg은 예시 로켓 " + name + "의 범위(" + shown(lo, hi) +
           " kg) 밖입니다. 임시 유도의 목표 범위를 잰 탑재 질량만 쓸 수 있습니다.";
  }
  const std::string with = std::string("예시 로켓 ") + name + ", 탑재 " + value(in.payload_kg) + " kg";
  if (in.kind == TargetKind::Circular) {
    if (c->empty()) return with + "으로는 원궤도 목표에 갈 수 없습니다(추정)." + hint(in.rocket, true, *c, *e);
    const double lo = c->shown_min_km(), hi = c->shown_max_km();
    if (in.alt_km < lo || in.alt_km > hi)
      return "목표 고도 " + outside(in.alt_km, lo, hi) + " km는 " + with + "으로 갈 수 있는 원궤도 고도(추정 " +
             shown(lo, hi) + " km) 밖입니다.";
    return {};
  }
  if (!(in.perigee_km < in.apogee_km)) return "근지점 고도는 원지점 고도보다 낮아야 합니다.";
  if (in.perigee_km < kMinPerigeeKm) return "근지점 고도는 150 km 이상이어야 합니다.";
  if (e->empty()) return with + "으로는 타원 목표에 갈 수 없습니다(추정)." + hint(in.rocket, false, *c, *e);
  const double lo = e->shown_min_km(), hi = e->shown_max_km();
  if (in.apogee_km < lo || in.apogee_km > hi)
    return "목표 원지점 고도 " + outside(in.apogee_km, lo, hi) + " km는 " + with + "으로 갈 수 있는 원지점 고도(추정 " +
           shown(lo, hi) + " km) 밖입니다.";
  return {};
}

std::string reachable_range_text(const MissionInputs& in) {
  const std::optional<TargetRange> c = circular_range(in.rocket, in.payload_kg);
  const std::optional<ApogeeRange> e = apogee_range(in.rocket, in.payload_kg);
  if (!c || !e) {
    const std::span<const RangeRow> rows = rows_of(in.rocket);
    return "탑재 질량 범위: " + shown(rows.front().payload_kg, rows.back().payload_kg) + " kg";
  }
  if (in.kind == TargetKind::Circular) {
    if (c->empty()) return "이 로켓·탑재로는 원궤도 목표에 갈 수 없습니다(추정)";
    return "이 로켓·탑재로 갈 수 있는 고도(추정): " + shown(c->shown_min_km(), c->shown_max_km()) + " km";
  }
  if (e->empty()) return "이 로켓·탑재로는 타원 목표에 갈 수 없습니다(추정)";
  return "이 로켓·탑재로 갈 수 있는 원지점 고도(추정): " + shown(e->shown_min_km(), e->shown_max_km()) + " km";
}

}  // namespace fts::sim
