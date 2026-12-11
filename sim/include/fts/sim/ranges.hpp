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
// Altitudes are measured from the equatorial radius 6,378,137 m. A range is empty (no target
// of that kind is reachable with the payload, estimate) when its minimum exceeds its maximum;
// both bounds are finite either way.
#include <optional>
#include <string>

#include "fts/sim/mission_types.hpp"

namespace fts::sim {

// Circular target: altitudes [km] reachable with this payload; payload_min_kg..payload_max_kg
// is the rocket's grid.
struct TargetRange {
  double payload_min_kg, payload_max_kg;
  double alt_min_km, alt_max_km;
  bool empty() const { return !(alt_min_km <= alt_max_km); }
};
// Elliptical target: apogee altitudes [km] reachable with this payload.
struct ApogeeRange {
  double apo_min_km, apo_max_km;
  bool empty() const { return !(apo_min_km <= apo_max_km); }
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
//   - circular: the range is not empty and holds the altitude;
//   - elliptical: perigee < apogee, perigee >= 150 km, the range is not empty and holds the
//     apogee.
// A range narrower than 1 km between its rounded bounds counts as empty (the screen shows the
// bounds rounded inwards).
std::string validate_inputs(const MissionInputs& in);

}  // namespace fts::sim
