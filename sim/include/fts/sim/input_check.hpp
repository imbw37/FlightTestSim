#pragma once
// Input checks before a mission starts (replaces the temporary guidance's range table). Only the
// format and the sanity of the values are checked here; whether the rocket can reach the
// target is decided by the pre-launch planner (run_mission reports its result).
#include <string>

#include "fts/sim/mission_types.hpp"

namespace fts::sim {

// Target orbit-altitude limits (altitude_ref.hpp) [km], decision 0007 section 2.9: perigee (or
// the circular altitude) >= 200 km, apogee <= 40,000 km. Below 200 km nothing was flown in the
// final check, and rocket B with a very light payload comes near the boundary where its last
// stage is no longer needed (decision 0007 section 4, limitation 3).
inline constexpr double kTargetAltitudeMinKm = 200.0;
inline constexpr double kTargetAltitudeMaxKm = 40000.0;

// Checks that keep the computation well defined: finite values, payload > 0, |latitude| < 90,
// the inclination reachable from the latitude (|lat| <= i <= 180 - |lat|), a valid date, local
// solar time in [0, 24), target altitudes > 0 (apogee >= perigee), satellite values >= 0,
// solar values and orbit days. Satellite-only mode: instead of the launch values, the orbit
// elements (finite, perigee >= 120 km, apogee >= perigee, inclination 0 .. 180 deg; fts_orbit's
// limits). Empty: valid; otherwise the first problem in Korean.
std::string check_mission_inputs(const MissionInputs& in);

// Ranges of the switched-on disturbances (decision 0006 section 2.8, the range the final check
// passed): misalignment 0 .. 0.40 deg, separation rates -2 .. 2 deg/s per axis, gust base
// altitude 2 .. 14 km, classical thickness 60 .. 300 m, 1997 half-width 150 or 300 m. Empty when
// valid; otherwise the first problem in Korean.
std::string check_disturbances(const DisturbanceInputs& d);

// Empty when the inputs may start a mission; otherwise the first problem in Korean:
// check_mission_inputs, then (launch mode) check_disturbances and the target altitudes within [kTargetAltitudeMinKm,
// kTargetAltitudeMaxKm] (circular: the altitude; elliptical: perigee >= minimum and
// apogee <= maximum). run_mission applies it.
std::string validate_inputs(const MissionInputs& in);

// The setup screen's line about the target altitudes (neutral, no reachability estimate).
std::string target_range_text();

}  // namespace fts::sim
