#pragma once
// Flight experiments of SPEC sections 6-9 (revision of section 13): pitch-over angle,
// nominal flights, the disturbance scan W1/W2, the gain rule D with the stability margins M,
// gimbal use U, thruster torques R, the final check F, the reported variants V, C1 and N1.
#include <filesystem>
#include <string>
#include <vector>

#include "experiment.hpp"

namespace fts::d3 {

struct CaseDef {
  std::string name;
  std::vector<std::string> settings;
  bool reference() const { return name == "reference"; }
};
// Reference case + the 12 sensitivity cases of SPEC 8.
std::vector<CaseDef> flight_cases();

// Prints the assumptions this experiment adds to the SPEC (each marked [가정]).
void print_assumptions();
// K: pitch-over angle theta_k (full-burn gravity turn ends at the target altitude).
bool step_kick(const std::filesystem::path& dir);
// Q: nominal flights without disturbances (max-q time and altitude, time histories, run time).
bool step_nominal(const std::filesystem::path& dir);
// W: W1 placement scan and W2 direction scan (SPEC 7.4), kappa 3 first, then the decided kappa.
bool step_scan(const std::filesystem::path& dir);
// D: gain rule kappa (SPEC 9.4) with the stability margins of step M (SPEC 9.3).
bool step_design(const std::filesystem::path& dir);
// U: gimbal use and the decided gimbal limits (SPEC 9.5).
bool step_use(const std::filesystem::path& dir);
// R: thruster torques (SPEC 9.6).
bool step_rcs(const std::filesystem::path& dir);
// F: final check (SPEC 9.7).
bool step_flights(const std::filesystem::path& dir);
// V: variants reported but not judged (SPEC 8), path deviation from the gust (SPEC 9.8).
bool step_variants(const std::filesystem::path& dir);
bool test_c1(const std::filesystem::path& dir);
bool test_n1(const std::filesystem::path& dir);
// S1: in every sensitivity case the controller schedules its gains from the reference model
// and only the plant side (and the margins) see the case (SPEC 8, 9.3).
bool test_s1(const std::filesystem::path& dir);
// BX: self-test of the bisection bracket confirmation.
bool test_bracket_check(const std::filesystem::path& dir);

}  // namespace fts::d3
