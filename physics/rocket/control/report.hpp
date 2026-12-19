#pragma once
// Output helpers for the D3 experiment program: summary text and CSV files.
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

namespace fts::d3 {

// Maximum that keeps a NaN (std::max drops it depending on the order), so that a verdict
// "worst <= tolerance" fails when any compared value is NaN.
inline double max_keep_nan(double a, double b) {
  if (a != a || b != b) return std::numeric_limits<double>::quiet_NaN();
  return a < b ? b : a;
}
inline double max_keep_nan(std::initializer_list<double> v) {
  double m = -std::numeric_limits<double>::infinity();
  for (double x : v) m = max_keep_nan(m, x);
  return m;
}

// printf-style line to stdout and to the summary buffer.
void say(const char* fmt, ...);
const std::string& summary_text();
void reset_summary();

const char* verdict(bool ok);

class Csv {
 public:
  Csv(const std::filesystem::path& path, const std::string& header);
  void row(const std::vector<double>& v, const std::string& prefix = "");

 private:
  std::ofstream out_;
};

}  // namespace fts::d3
