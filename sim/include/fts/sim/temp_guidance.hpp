#pragma once
// Temporary upper-stage guidance of the demo prototype (design 6.3). A demonstration rule
// with no source behind it; D4 replaces it with real guidance.
//
// The function is called by d3::Flight at the start of every control frame after the last
// stage has been ignited (FlightConfig::upper_guidance). Two-body quantities use
// fts::c::GM_EARTH; the target radius is measured from the equatorial radius,
// r_t = 6,378,137 m + h.
//
// The orbit plane is corrected in two places.
// - Launch: most of the error is removed by the provisional launch-azimuth speed
//   (provisional.cpp, Ruling 8). The residual at last-stage ignition is A 51.53 deg and
//   B 51.49 deg for a 51.6 deg target. With the circular speed in the azimuth formula it was
//   47.96 / 48.36 deg.
// - Last stage: the residual is removed in the last stage's burns. The horizontal part of
//   the thrust is aimed along the velocity-to-gain towards the target-inclination azimuth at
//   the current latitude (target_azimuth). The branch follows the current motion, north- or
//   southward, which continues the launch azimuth's northward branch.
//   - Most of the turn happens in the first burn, where the speed is low and the latitude is
//     still far from the plane's northernmost point. In 6DOF this is not dearer than
//     correcting in the circularisation burn alone: B 803 vs 790 kg left, A 101.7 vs
//     101.6 kg.
//   - It also copes with large errors (3.6 deg in the point-mass test). The circularisation
//     burn alone cannot: near the northernmost point it needs a ~20 deg turn, and point-mass
//     A 500 km ran dry at 238 x 500 km.
//
// Circular target (altitude h):
//   1. First burn: engine on. Steer at the velocity's flight-path angle, with the horizontal
//      component along the velocity-to-gain to the speed, at the current radius, of the
//      ellipse from here to r_t, pointed along the target azimuth. Cut off when the two-body
//      apogee radius reaches r_t (or the orbit is unbound).
//   2. Coast: steer along the in-plane horizontal direction of motion, the unit vector in
//      the orbit plane perpendicular to r.
//   3. Re-ignite when the two-body time to apogee is at most half the burn time of the
//      circularisation dv = sqrt(mu / r_a) - v_a (rocket equation, current mass), or at once
//      if the vehicle is already past apogee.
//   4. Circularisation burn: the horizontal velocity-to-gain to sqrt(mu / r_t) along the
//      target azimuth.
//      - Pitch: from the horizontal by the angle whose radial acceleration makes the radius
//        reach r_t with zero radial velocity at the predicted burnout. The radial
//        acceleration is linear in time over the time-to-go T (the radial channel of
//        linear-tangent/PEG-style guidance). Below T = 30 s it only nulls the radial
//        velocity. |sin(pitch)| <= 0.7. When the profile asks to dive beyond that limit
//        (re-ignition a few km above r_t in a short burn: the apogee drifts in a long coast,
//        6 km for B 1,000 kg at 3,104 km), it only nulls the radial velocity and keeps the
//        radius error; saturating there left 2,847 x 3,360 km.
//      - The direction is frozen for the last 4 s of predicted burn time.
//      - Cut off and finish when the two-body semi-major axis reaches r_t. Without the
//        pitch (purely horizontal thrust) this cutoff leaves a burn that straddles apogee
//        eccentric (Task 2 trial: 232 x 568 km for a 400 km target).
// Elliptical target (apogee h_a): step 1 with r_a = 6,378,137 m + h_a, then finish.
// Always finishes:
//   - with no propellant left and the engine off it returns finished (Flight also ends 1 s
//     after depletion);
//   - an unbound orbit during the coast finishes at once;
//   - a failed ascent finishes when the vehicle falls back below 100 km above the
//     equatorial radius (d3 has no ground contact; the orbit run then ends as a reentry).
// Steering directions are horizontal-dominant and within a few tens of degrees of the
// direction of motion. They stay far from the command's roll reference (close to the
// launch-plane normal), so from_direction cannot degenerate. A direction that is not
// finite is not sent.
//
// The returned function keeps its phase in its own state: use one per flight.
#include "flight.hpp"  // d3::UpperStageGuidance, d3::VehicleSpec
#include "fts/sim/mission_types.hpp"

namespace fts::sim {

d3::UpperStageGuidance make_temp_guidance(const MissionInputs& in, const d3::VehicleSpec& v);

// Inertial azimuth [rad, from north towards east] of the horizontal direction at geocentric
// latitude lat whose orbit has inclination incl: sin(az) = cos(incl) / cos(lat). ascending =
// northward branch (az in [-pi/2, pi/2]); otherwise pi - az. When |lat| is beyond what the
// inclination reaches (no solution), due east for incl < 90 deg and due west (-pi/2) for
// incl > 90 deg, the azimuths nearest the target plane. Never NaN.
double target_azimuth(double lat, double incl, bool ascending);

}  // namespace fts::sim
