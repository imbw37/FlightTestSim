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

}  // namespace fts::d4
