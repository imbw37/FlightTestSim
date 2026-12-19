#pragma once
// Verification tests of SPEC 11 run without the 6DOF flight (tests_d4.cpp).
#include <vector>

namespace fts::d4 {

bool test_v1();
bool test_v2();
bool test_v3(std::vector<double>* cutoff_residuals, std::vector<double>* mass_checks);
bool test_v4(std::vector<double>* cutoff_residuals, std::vector<double>* mass_checks);
bool test_v5(const std::vector<double>& cutoff_residuals);
bool test_v7();
bool test_v8(const std::vector<double>& mass_checks);
// regression tests of the phase-1 review findings (SPEC revision 1)
bool test_r1();
bool test_r2();
bool test_r3();
bool test_r4();
bool test_r5();

}  // namespace fts::d4
