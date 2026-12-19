#pragma once
// Gauss-Legendre rules on [-1, 1] (cached per order).
#include <vector>

namespace fts::d3 {

struct GaussRule {
  std::vector<double> x, w;
};

const GaussRule& gauss_legendre_rule(int n);  // 1 <= n <= 32

}  // namespace fts::d3
