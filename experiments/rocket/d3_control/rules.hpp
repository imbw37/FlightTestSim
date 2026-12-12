#pragma once
// Rule parameters of the D3 experiment in one place (SPEC sections 7-10). Everything here
// may change when the SPEC changes: disturbance sizes and shapes, direction lists and how
// the sizing direction is chosen, pass criteria, margin factors, search brackets.
#include <array>

namespace fts::d3::rules {

// ---------------------------------------------------------------- disturbances (SPEC 7)
inline constexpr double kMisalignDeg = 0.25;          // thrust misalignment, fixed in the body
inline constexpr double kSepRatePitchYawDps = 2.0;    // added after each separation, pitch and yaw each
inline constexpr double kSepRateRollDps = 0.0;
// Gust: 1 - cos in time, horizontal, blowing towards (launch azimuth + direction).
// Shape W(t) = W_peak/2 (1 - cos(2 pi (t - t0)/T)), t0 = max-q time of the nominal flight.
inline constexpr double kGustPeakMps = 20.0;
inline constexpr double kGustDurationS = 3.0;
// Default directions (used where no sizing direction is selected, e.g. probe runs).
inline constexpr double kDefaultGustAzDeg = 90.0;     // 0 = tailwind, 180 = headwind
inline constexpr double kDefaultMisalignAzDeg = 45.0; // from +pitch about the body axis
// Direction scan (step W): candidates and the metrics that pick the sizing directions.
inline constexpr std::array<double, 4> kGustDirectionsDeg = {0, 90, 180, 270};
inline constexpr std::array<double, 5> kMisalignAzimuthsDeg = {0, 90, 180, 270, 45};
inline constexpr const char* kAngleDirectionMetric = "gimbal_max";        // largest gimbal angle
inline constexpr const char* kRateDirectionMetric = "gimbal_rate_max";    // largest gimbal rate
inline constexpr const char* kWorstMisalignMetric = "gimbal_max";         // per gust direction (F)
// Which directions each search uses: true = every sizing direction (angle, rate, extra);
// false = only its own direction (+ extra). SPEC 9 names the angle direction for theta_min
// and the rate direction for r_min.
inline constexpr bool kAngleSearchAllDirections = false;
inline constexpr bool kRateSearchAllDirections = false;
// Roll-thruster sizing case [가정]: roll rate at lift-off and after every separation.
inline constexpr double kRollSizingRateDps = 2.0;

// ---------------------------------------------------------------- pass criteria (SPEC 9)
inline constexpr double kMaxAttitudeErrorDeg = 1.0;
inline constexpr double kWindowAttitudeErrorDeg = 3.0;
inline constexpr double kWindowS = 3.0;               // after each separation / re-ignition
inline constexpr double kMaxAlphaDeg = 5.0;
inline constexpr double kMaxQRegionFraction = 0.8;    // "max-q region": q >= 0.8 q_max [가정]
inline constexpr double kMaxSaturationS = 1.0;
inline constexpr double kSaturationGapBridgeS = 0.1;  // shorter gaps join episodes [가정]
inline constexpr double kN1MaxErrorDiffDeg = 0.01;    // N1: same-time attitude-error difference

// ---------------------------------------------------------------- margins and searches (SPEC 9)
inline constexpr double kGimbalMargin = 1.5;          // decided = margin * s_min * (theta_min, r_min)
inline constexpr double kTauMargin = 1.5;             // tau = tau_max / margin [가정]
inline constexpr double kThrusterMargin = 1.5;        // torque = margin * smallest passing [가정]
inline constexpr double kJointScaleMin = 1.0, kJointScaleMax = 4.0;  // s range of the joint search
// Brackets {passing end, failing end} and geometric bisection iterations.
inline constexpr std::array<double, 2> kTauBracket = {0.01, 0.4};          // [s]
inline constexpr std::array<double, 2> kAngleBracketDeg = {15.0, 0.1};
inline constexpr std::array<double, 2> kRateBracketDps = {150.0, 0.5};
inline constexpr std::array<double, 2> kRcsPitchYawBracket = {1e5, 10.0};  // [N m]
inline constexpr std::array<double, 2> kRcsRollBracket = {1e5, 1.0};       // [N m]
inline constexpr int kSearchIterations = 8;
inline constexpr int kJointSearchIterations = 7;

}  // namespace fts::d3::rules
