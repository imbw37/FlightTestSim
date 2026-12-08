#pragma once
// Output helpers for the D3 experiment program: summary text and CSV files.
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace fts::d3 {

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
