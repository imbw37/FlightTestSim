#pragma once
// Altitude references of the product, in one place (stage-2 plan section 3: the coordinator's
// proposal, NOT yet confirmed by the user; if the user decides otherwise, change only this file).
//   - orbit altitude (target, perigee, apogee): distance from the Earth's centre minus the
//     equatorial radius 6,378,137 m. The reference of the guidance and of its two-body
//     elements (D4 SPEC 1.1); a geodetic altitude changes along a circular orbit and cannot be
//     a target.
//   - current altitude (ascent altitude, the satellite's altitude, the 120 km reentry rule):
//     geodetic, above the WGS-84 ellipsoid (the atmosphere follows the ellipsoid).
// The screen names them differently: "궤도 고도(적도 반지름 기준)", "현재 고도(지표 기준)".
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

namespace fts::sim {

inline constexpr double kOrbitAltitudeRadius = 6378137.0;  // [m]

// Orbit altitude [m] of a geocentric radius [m], and back.
inline double orbit_altitude_m(double radius_m) { return radius_m - kOrbitAltitudeRadius; }
inline double orbit_radius_m(double altitude_m) { return kOrbitAltitudeRadius + altitude_m; }

// Current altitude [m] of an Earth-fixed position.
inline double current_altitude_m(const Vec3& r_ecef) { return ecef_to_geodetic(r_ecef).h; }

}  // namespace fts::sim
