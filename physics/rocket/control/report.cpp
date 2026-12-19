#include "report.hpp"

#include <cstdarg>
#include <cstdio>
#include <stdexcept>

namespace fts::d3 {

namespace {
std::string& buffer() {
  static std::string s;
  return s;
}
}  // namespace

void say(const char* fmt, ...) {
  char buf[8192];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  std::fputs(buf, stdout);
  std::fputc('\n', stdout);
  std::fflush(stdout);
  buffer() += buf;
  buffer() += '\n';
}

const std::string& summary_text() { return buffer(); }
void reset_summary() { buffer().clear(); }

const char* verdict(bool ok) { return ok ? "PASS" : "FAIL"; }

Csv::Csv(const std::filesystem::path& path, const std::string& header) : out_(path) {
  if (!out_) throw std::runtime_error("cannot write " + path.string());
  out_ << header << '\n';
}

void Csv::row(const std::vector<double>& v, const std::string& prefix) {
  out_ << prefix;
  for (std::size_t i = 0; i < v.size(); ++i) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.10g", v[i]);
    out_ << (i || !prefix.empty() ? "," : "") << buf;
  }
  out_ << '\n';
}

}  // namespace fts::d3
