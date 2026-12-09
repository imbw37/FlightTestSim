#pragma once
// Temporary upper-stage guidance of the demo prototype (design 6.3). A demonstration rule
// with no source behind it; D4 replaces it with real guidance.
//
// The function is called by d3::Flight at the start of every control frame after the last
// stage has been ignited (FlightConfig::upper_guidance). Two-body quantities use
// fts::c::GM_EARTH; the target radius is measured from the equatorial radius,
// r_t = 6,378,137 m + h.
//
// Circular target (altitude h):
//   1. First burn: engine on, no steering (the D3 command keeps the inertial velocity
//      direction). Cut off when the two-body apogee radius reaches r_t (or the orbit is
//      unbound).
//   2. Coast: steer along the in-plane horizontal direction of motion, the unit vector in
//      the orbit plane perpendicular to r.
//   3. Re-ignite when the two-body time to apogee is at most half the burn time of the
//      circularisation dv = sqrt(mu / r_a) - v_a (rocket equation, current mass), or at once
//      if the vehicle is already past apogee.
//   4. Circularisation burn: thrust in the orbit plane, pitched from the horizontal
//      direction of motion by the angle whose radial acceleration makes the radius reach
//      r_t with zero radial velocity at the predicted burnout (radial acceleration linear
//      in time over the time-to-go, the radial channel of linear-tangent/PEG-style
//      guidance; |sin(pitch)| <= 0.7). The direction is frozen for the last 4 s of
//      predicted burn time. Cut off and finish when the two-body semi-major axis reaches
//      r_t. Without the pitch (purely horizontal thrust) this cutoff leaves a burn that
//      straddles apogee eccentric (Task 2 trial: 232 x 568 km for a 400 km target).
// Elliptical target (apogee h_a): step 1 with r_a = 6,378,137 m + h_a, then finish.
// Always finishes: with no propellant left and the engine off it returns finished (Flight
// also ends 1 s after depletion), an unbound orbit during the coast finishes at once, and a
// failed ascent finishes when the vehicle falls back below 100 km above the equatorial
// radius (d3 has no ground contact; the orbit run then ends as a reentry).
// Steering directions lie in the orbit plane, so they stay near 90 deg from the command's
// roll reference (close to the launch-plane normal) and cannot make it degenerate; a
// direction that is not finite is not sent.
//
// The returned function keeps its phase in its own state: use one per flight.
#include "flight.hpp"  // d3::UpperStageGuidance, d3::VehicleSpec
#include "fts/sim/mission_types.hpp"

namespace fts::sim {

d3::UpperStageGuidance make_temp_guidance(const MissionInputs& in, const d3::VehicleSpec& v);

}  // namespace fts::sim
