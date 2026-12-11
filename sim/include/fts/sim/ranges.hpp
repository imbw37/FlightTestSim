#pragma once
// Target ranges of the temporary guidance (design 6.1) and the start-button input check.
//
// The table (src/ranges_table.inc) is measured by fts_make_ranges (sim/tools/make_ranges.cpp)
// on a payload grid, A 100-600 kg and B 1,000-6,000 kg, with the default launch conditions
// (35.0 deg N, inclination 51.6 deg). Its comment records the commit, the date and the rules:
//   - lower limit: the apogee at last-stage ignition + 20 km (the ascent before the last stage
//     does not depend on the target, so a lower target cannot be reached);
//   - circular upper limit: dv1 + dv2 <= 0.95 dv_avail (impulsive model) and a predicted
//     separation <= 2,700 s (the 6DOF flight ends at 3,000 s);
//   - elliptical: apogee from max(lower limit, the smallest apogee whose cutoff leaves a
//     perigee >= 150 km) to the apogee where the first burn has spent 0.95 dv_avail.
// Between grid payloads the limits are interpolated linearly. At other sites and inclinations
// the ranges are approximate: a mission inside them can still end as "목표 미달".
// Altitudes are measured from the equatorial radius 6,378,137 m.
//
// One rule for the screen and the check: the bounds are shown and checked rounded inwards to
// whole km (shown_min_km / shown_max_km). validate_inputs accepts exactly the targets between
// them, and empty() (no whole km left: no target of that kind is reachable with the payload,
// estimate) is exactly when validate_inputs answers "... 갈 수 없습니다(추정)". The raw
// interpolated bounds are always finite.
#include <cmath>
#include <optional>
#include <string>

#include "fts/sim/mission_types.hpp"

namespace fts::sim {

// Circular target: altitudes [km] reachable with this payload; payload_min_kg..payload_max_kg
// is the rocket's grid.
struct TargetRange {
  double payload_min_kg, payload_max_kg;
  double alt_min_km, alt_max_km;  // interpolated limits
  double shown_min_km() const { return std::ceil(alt_min_km); }
  double shown_max_km() const { return std::floor(alt_max_km); }
  bool empty() const { return !(shown_min_km() <= shown_max_km()); }
};
// Elliptical target: apogee altitudes [km] reachable with this payload.
struct ApogeeRange {
  double apo_min_km, apo_max_km;  // interpolated limits
  double shown_min_km() const { return std::ceil(apo_min_km); }
  double shown_max_km() const { return std::floor(apo_max_km); }
  bool empty() const { return !(shown_min_km() <= shown_max_km()); }
};

// nullopt when the payload is outside the rocket's grid (or not a number).
std::optional<TargetRange> circular_range(RocketId rocket, double payload_kg);
std::optional<ApogeeRange> apogee_range(RocketId rocket, double payload_kg);

// Empty when the inputs may start a mission; otherwise the first problem in Korean.
// Checks, in order:
//   - check_mission_inputs (mission.hpp): finite values, payload > 0, latitude, the
//     inclination reachable from the latitude (|lat| <= i <= 180 - |lat|), date, local
//     solar time, target altitudes > 0, satellite and solar values, orbit days;
//   - payload within the rocket's grid;
//   - circular: the range is not empty and shown_min_km <= altitude <= shown_max_km;
//   - elliptical: perigee < apogee, perigee >= 150 km, the range is not empty and
//     shown_min_km <= apogee <= shown_max_km.
// Messages print the range's shown bounds and the user's value with as many decimals as it
// takes not to read as inside them (914.4 km against 281 ~ 914 km).
std::string validate_inputs(const MissionInputs& in);

// The setup screen's range line for the inputs' rocket, payload and kind of target. Numbers are
// the shown bounds, formatted as validate_inputs prints them:
//   circular    "이 로켓·탑재로 갈 수 있는 고도(추정): 281 ~ 914 km"
//   elliptical  "이 로켓·탑재로 갈 수 있는 원지점 고도(추정): 18,525 ~ 65,402 km"
//   empty range "이 로켓·탑재로는 원궤도 목표에 갈 수 없습니다(추정)" (타원 목표 likewise)
//   payload outside the grid or not a number: the grid, "탑재 질량 범위: 100 ~ 600 kg"
std::string reachable_range_text(const MissionInputs& in);

}  // namespace fts::sim
