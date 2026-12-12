#pragma once
// Flight experiments of SPEC sections 6-9: pitch-over angle, sensitivity cases, the searches
// for the decided values, the reference flights F1/F2, C1 and N1.
#include <filesystem>
#include <string>
#include <vector>

#include "experiment.hpp"

namespace fts::d3 {

struct CaseDef {
  std::string name;
  std::vector<std::string> settings;
};
// Reference case + the SPEC 8 sensitivity cases (all with the reference disturbances).
std::vector<CaseDef> flight_cases();

// W: disturbance directions (SPEC 7).
bool step_directions(const std::filesystem::path& dir);
// K: pitch-over angle theta_k (full-burn gravity turn ends at the target altitude).
bool step_kick(const std::filesystem::path& dir);
// Q: nominal flight without disturbances: max-q time (gust start) and the time histories.
bool step_nominal(const std::filesystem::path& dir);
// D: design scan (kappa, wn_min, integral) on all cases with a fast actuator.
bool step_design(const std::filesystem::path& dir);
// T: actuator time constant search. G: gimbal angle and rate limits. R: thruster torques.
bool step_tau(const std::filesystem::path& dir);
bool step_gimbal(const std::filesystem::path& dir);       // angle
bool step_gimbal_rate(const std::filesystem::path& dir);  // rate
bool step_gimbal_pair(const std::filesystem::path& dir);  // joint margin s_min
bool step_rcs(const std::filesystem::path& dir);
// F: reference flights F1 (A), F2 (B) and all sensitivity cases with the decided values.
bool step_flights(const std::filesystem::path& dir);
bool test_c1(const std::filesystem::path& dir);
bool test_n1(const std::filesystem::path& dir);
// BX: self-test of the bisection bracket confirmation.
bool test_bracket_check(const std::filesystem::path& dir);

}  // namespace fts::d3
