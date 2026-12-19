#pragma once
// Validation tests of SPEC section 10 (one function per test, results written to `dir`).
#include <filesystem>

namespace fts::d3 {

bool test_m1(const std::filesystem::path& dir);
bool test_j1(const std::filesystem::path& dir);
bool test_j1b(const std::filesystem::path& dir);
bool test_j2(const std::filesystem::path& dir);
bool test_a0(const std::filesystem::path& dir);
bool test_a1(const std::filesystem::path& dir);
bool test_a2(const std::filesystem::path& dir);
bool test_w0(const std::filesystem::path& dir);  // gust models (tests_control.cpp)
bool test_c2(const std::filesystem::path& dir);  // command smoothing
bool test_g1(const std::filesystem::path& dir);  // margin computation

}  // namespace fts::d3
