#include "fts/sim/app_logic.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string_view>
#include <system_error>
#include <vector>

namespace fts::sim {

namespace fs = std::filesystem;

std::vector<fs::path> data_dir_candidates(const fs::path& exe_dir, const fs::path& cwd) {
  std::vector<fs::path> out;
  const auto add = [&out](const fs::path& p) {
    const fs::path n = p.lexically_normal();
    if (std::find(out.begin(), out.end(), n) == out.end()) out.push_back(n);
  };
  if (!exe_dir.empty()) {
    add(exe_dir / "data");
    add(exe_dir / ".." / "data");
  }
  if (!cwd.empty()) add(cwd / "data");
  return out;
}

std::optional<fs::path> find_data_dir(const fs::path& exe_dir, const fs::path& cwd) {
  for (const fs::path& dir : data_dir_candidates(exe_dir, cwd)) {
    std::error_code ec;
    if (fs::is_regular_file(dir / "gravity" / "EGM2008_120.gfc", ec)) return dir;
  }
  return std::nullopt;
}

namespace {
fs::path working_dir() {
  std::error_code ec;
  fs::path p = fs::current_path(ec);
  return ec ? fs::path{} : p;
}
}  // namespace

std::vector<fs::path> data_dir_candidates(const fs::path& exe_dir) {
  return data_dir_candidates(exe_dir, working_dir());
}

std::optional<fs::path> find_data_dir(const fs::path& exe_dir) { return find_data_dir(exe_dir, working_dir()); }

std::string path_utf8(const fs::path& p) {
  const std::u8string s = p.u8string();
  return std::string(s.begin(), s.end());
}

bool window_drawable(int w, int h) { return w > 0 && h > 0; }

void apply_rocket_defaults(MissionInputs& in, RocketId rocket, TargetKind kind) {
  if (in.rocket != rocket) in.dist.gust_base_km = rocket == RocketId::A ? 8 : 6;
  in.rocket = rocket;
  in.kind = kind;
  if (rocket == RocketId::A) in.payload_kg = 300;
  else in.payload_kg = kind == TargetKind::Elliptical ? 1500 : 5000;
}

std::optional<double> remaining_time_s(double elapsed_s, double fraction) {
  if (!(fraction > 0)) return std::nullopt;
  if (fraction >= 1) return 0.0;
  return elapsed_s * (1 - fraction) / fraction;
}

std::string clock_text(double seconds) {
  constexpr double kMax = 1e9;  // keeps the conversion defined for any estimate
  const long long s = seconds > 0 ? static_cast<long long>(std::floor(std::min(seconds, kMax))) : 0;
  char buf[48];
  if (s >= 3600)
    std::snprintf(buf, sizeof buf, "%lld:%02lld:%02lld", s / 3600, s / 60 % 60, s % 60);
  else
    std::snprintf(buf, sizeof buf, "%lld:%02lld", s / 60, s % 60);
  return buf;
}

InclinationRange shown_inclination_range(double site_lat_deg) {
  // Tenths n with n / 10 on the accepted side of each bound, compared as check_mission_inputs
  // compares (|lat| <= i, i <= 180 - |lat|). n / 10.0 is the double that "%.1f" text parses
  // back to.
  const double lat = std::fabs(site_lat_deg), hi = 180 - lat;
  double n_min = std::round(lat * 10), n_max = std::round(hi * 10);
  if (n_min / 10 < lat) n_min += 1;
  if (n_max / 10 > hi) n_max -= 1;
  return {n_min / 10, n_max / 10};
}

std::string inclination_range_text(double site_lat_deg) {
  const InclinationRange r = shown_inclination_range(site_lat_deg);
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.1f° ~ %.1f°", r.min_deg, r.max_deg);
  return buf;
}

fs::path utf8_path(const std::string& s) { return fs::path(std::u8string(s.begin(), s.end())); }

std::string check_settings_name(const std::string& name) {
  if (name.find_first_not_of(' ') == std::string::npos) return "설정 이름을 적으십시오.";
  if (name.size() > 200) return "설정 이름이 너무 깁니다 (200바이트까지).";
  const bool bad_char = std::any_of(name.begin(), name.end(), [](char ch) {
    return std::string_view("\\/:*?\"<>|").find(ch) != std::string_view::npos || (ch >= 0 && ch < 32);
  });
  if (bad_char || name.back() == '.' || name.back() == ' ')
    return "설정 이름에 쓸 수 없는 글자가 있습니다 (\\ / : * ? \" < > |, 끝의 점이나 빈칸).";
  return {};
}

std::vector<std::string> list_settings(const fs::path& dir) {
  std::vector<std::string> names;
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    if (!it->is_regular_file(ec) || it->path().extension() != ".json") continue;
    names.push_back(path_utf8(it->path().stem()));
  }
  std::sort(names.begin(), names.end());
  return names;
}

CommandLine parse_command_line(const std::vector<std::string>& args) {
  CommandLine c;
  c.usage = "usage: FlightTestSim [--auto-demo <out_dir>] [--rocket A|B] [--mode launch|satellite] "
            "[--days N (0 < N <= 7305)]";
  c.auto_demo = std::find(args.begin(), args.end(), "--auto-demo") != args.end();
  for (std::size_t i = 1; i < args.size(); i += 2) {
    const std::string& arg = args[i];
    if (i + 1 >= args.size()) {  // every option takes a value
      c.ok = false;
      return c;
    }
    const std::string& value = args[i + 1];
    if (arg == "--auto-demo") {
      c.demo_out = utf8_path(value);
    } else if (arg == "--rocket" && (value == "A" || value == "B")) {
      c.rocket = value == "A" ? RocketId::A : RocketId::B;
    } else if (arg == "--mode" && (value == "launch" || value == "satellite")) {
      c.mode = value == "launch" ? MissionMode::Launch : MissionMode::SatelliteOnly;
    } else if (arg == "--days") {
      char* end = nullptr;
      const double d = std::strtod(value.c_str(), &end);
      if (end == value.c_str() || *end != '\0' || !(d > 0 && d <= 7305)) {
        c.ok = false;
        return c;
      }
      c.days = d;
    } else {
      c.ok = false;
      return c;
    }
  }
  return c;
}

}  // namespace fts::sim
