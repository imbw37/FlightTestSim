#pragma once
// Rule parameters of the D3 experiment in one place (SPEC sections 5-10, revision of 13).
// Everything here may change when the SPEC changes: disturbance sizes and shapes, scan
// lists, pass criteria, margin factors, search brackets.
#include <array>

namespace fts::d3::rules {

// ---------------------------------------------------------------- actuator and command (SPEC 5, 6)
inline constexpr double kActuatorTauS = 0.05;          // actual actuator and the gain design (SPEC 5)
inline constexpr double kActuatorSlowTauS = 0.074;     // sensitivity case "actuator slow" (actual only)
inline constexpr double kActuatorFastTauS = 0.03;      // reported variant "actuator fast" (actual only)
inline constexpr double kCmdRateLimitDps = 2.0;        // applied command rate limit [가정]
inline constexpr double kCmdAccelLimitDps2 = 1.0;      // applied command angular acceleration limit [가정]
inline constexpr std::array<double, 2> kCmdAccelVariantsDps2 = {0.5, 2.0};  // reported variants
inline constexpr double kStageCoastS = 2.0;            // separation -> next ignition [가정]
inline constexpr double kCoastVariantS = 5.0;          // reported variant

// ---------------------------------------------------------------- disturbances (SPEC 7)
inline constexpr double kMisalignDeg = 0.40;           // thrust misalignment, fixed in the body (7.1)
inline constexpr double kMisalignVariantDeg = 0.25;    // reported variant
inline constexpr double kSepRatePitchYawDps = 2.0;     // added after each separation, pitch and yaw each (7.2)
inline constexpr double kSepRateVariantDps = 4.4;      // reported variant
inline constexpr double kSepRateRollDps = 0.0;
// Gust (7.3): NASA/TM-2008-215633 discrete gusts, magnitude a function of geodetic altitude,
// horizontal, blowing towards (launch azimuth + direction); 0 = tailwind, 180 = headwind.
enum class GustModel { None = 0, Classical = 1, Model1997 = 2, TimeCosine = 3 };
struct GustShape {
  GustModel model;
  double length_m;  // classical: thickness lambda; 1997 model: half width d_m
  const char* name;
};
inline constexpr std::array<GustShape, 5> kGustShapes = {{{GustModel::Classical, 60, "C60"},
                                                          {GustModel::Classical, 150, "C150"},
                                                          {GustModel::Classical, 300, "C300"},
                                                          {GustModel::Model1997, 150, "M150"},
                                                          {GustModel::Model1997, 300, "M300"}}};
inline constexpr std::array<double, 7> kGustBaseAltitudesKm = {2, 4, 6, 8, 10, 12, 14};  // W1
inline constexpr double kGustWindowBeforeS = 1.0;      // gust window: entry - 1 s ..
inline constexpr double kGustWindowAfterS = 7.0;       //              .. exit + 7 s
// First-result gust (reported variant): 1 - cos in time, peak 20 m/s, 3 s, from the max-q time.
inline constexpr double kTimeGustPeakMps = 20.0;
inline constexpr double kTimeGustDurationS = 3.0;
// Scan W (7.4): W1 at one direction pair, W2 over all directions.
inline constexpr double kW1GustAzDeg = 90.0;
inline constexpr double kW1MisalignAzDeg = 45.0;
inline constexpr std::array<double, 4> kGustDirectionsDeg = {0, 90, 180, 270};
inline constexpr std::array<double, 5> kMisalignAzimuthsDeg = {0, 90, 180, 270, 45};
inline constexpr double kWFirstKappa = 3.0;            // W runs with kappa 3 first (7.4 item 4)
// Roll-thruster sizing case (9.6) [가정]: roll rate at lift-off and after every separation.
inline constexpr double kRollSizingRateDps = 2.0;

// ---------------------------------------------------------------- pass criteria (SPEC 9.2)
inline constexpr double kMaxAttitudeErrorDeg = 1.0;
inline constexpr double kWindowAttitudeErrorDeg = 3.0;
inline constexpr double kWindowS = 3.0;                // after each separation / re-ignition
inline constexpr double kMaxAlphaDeg = 5.0;
inline constexpr double kMaxQRegionFraction = 0.8;     // "max-q region": q >= 0.8 q_max [가정]
inline constexpr double kMaxSaturationS = 1.0;
inline constexpr double kSaturationGapBridgeS = 0.1;   // shorter gaps join episodes [가정]
inline constexpr double kN1MaxErrorDiffDeg = 0.01;     // N1: same-time attitude-error difference
// Stability margins (9.2, 9.3): reference case / sensitivity cases.
inline constexpr double kGainMarginRefDb = 6.0, kPhaseMarginRefDeg = 30.0;
inline constexpr double kGainMarginSensDb = 3.0, kPhaseMarginSensDeg = 20.0;

// ---------------------------------------------------------------- decisions (SPEC 9.4-9.6)
inline constexpr std::array<double, 6> kKappaCandidates = {1.2, 1.5, 2, 2.5, 3, 4};  // step D
inline constexpr double kStage1ErrorMarginFactor = 1.5;  // stage-1 burn error <= 1 deg / 1.5 [가정]
inline constexpr double kGimbalMargin = 1.5;           // decided = margin x use, rounded up [가정]
inline constexpr double kGimbalAngleStepDeg = 0.1, kGimbalRateStepDps = 0.1;
inline constexpr double kThrusterMargin = 1.5;         // torque = margin x smallest passing [가정]
// Bracket {passing end, failing end} and geometric bisection iterations (step R).
inline constexpr std::array<double, 2> kRcsPitchYawBracket = {1e5, 10.0};  // [N m]
inline constexpr std::array<double, 2> kRcsRollBracket = {1e5, 1.0};       // [N m]
inline constexpr int kSearchIterations = 8;
// Windows that label where a gimbal maximum occurred (step U) [가정].
inline constexpr double kKickWindowAfterS = 5.0;       // pitch-over: kick start .. air-relative start + 5 s
inline constexpr double kIgnitionWindowS = 5.0;        // after each upper-stage ignition / re-ignition

}  // namespace fts::d3::rules
