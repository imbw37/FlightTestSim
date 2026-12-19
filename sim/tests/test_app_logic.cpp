#include <doctest/doctest.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <random>
#include <string>
#include <system_error>

#include "fts/sim/app_logic.hpp"
#include "fts/sim/mission.hpp"

namespace fs = std::filesystem;
using namespace fts::sim;

namespace {

// A fresh empty folder under the system temporary folder, removed at the end of the test.
class TempDir {
 public:
  TempDir() {
    std::random_device rd;
    path_ = fs::temp_directory_path() / ("fts_app_logic_" + std::to_string(rd()) + std::to_string(rd()));
    fs::create_directories(path_);
  }
  ~TempDir() {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  const fs::path& path() const { return path_; }

 private:
  fs::path path_;
};

// Makes `dir` a data folder: gravity/EGM2008_120.gfc exists (contents do not matter here).
void make_data_dir(const fs::path& dir) {
  fs::create_directories(dir / "gravity");
  std::ofstream(dir / "gravity" / "EGM2008_120.gfc") << "gfc 0 0 1.0 0.0\n";
}

// Changes the working directory for one scope.
class WorkingDir {
 public:
  explicit WorkingDir(const fs::path& p) : old_(fs::current_path()) { fs::current_path(p); }
  ~WorkingDir() {
    std::error_code ec;
    fs::current_path(old_, ec);
  }
  WorkingDir(const WorkingDir&) = delete;
  WorkingDir& operator=(const WorkingDir&) = delete;

 private:
  fs::path old_;
};

std::string bytes(const std::u8string& s) { return std::string(s.begin(), s.end()); }

}  // namespace

TEST_CASE("missing gravity file reports error") {
  TempDir tmp;
  const fs::path exe = tmp.path() / "bin";
  const fs::path cwd = tmp.path() / "work";
  fs::create_directories(exe);
  fs::create_directories(cwd);
  CHECK_FALSE(find_data_dir(exe, cwd).has_value());

  // A data folder without the gravity file is not a data folder.
  fs::create_directories(exe / "data" / "gravity");
  fs::create_directories(cwd / "data");
  CHECK_FALSE(find_data_dir(exe, cwd).has_value());

  // The searched folders, for the setup screen's message: <exe>/data, <exe>/../data, ./data.
  const std::vector<fs::path> c = data_dir_candidates(exe, cwd);
  REQUIRE(c.size() == 3);
  CHECK(c[0] == exe / "data");
  CHECK(c[1] == tmp.path() / "data");
  CHECK(c[2] == cwd / "data");
  // the working directory next to the exe is searched once
  CHECK(data_dir_candidates(exe, exe).size() == 2);
  // an unknown exe folder (empty path) leaves the working directory
  CHECK(data_dir_candidates(fs::path{}, cwd) == std::vector<fs::path>{cwd / "data"});

  // The one-argument form searches the current working directory.
  WorkingDir in_cwd(cwd);
  CHECK_FALSE(find_data_dir(exe).has_value());
  CHECK(data_dir_candidates(exe).back() == fs::current_path() / "data");
}

TEST_CASE("data dir found next to exe") {
  TempDir tmp;
  const fs::path exe = tmp.path() / "bin";
  const fs::path cwd = tmp.path() / "work";
  fs::create_directories(exe);
  fs::create_directories(cwd);

  make_data_dir(cwd / "data");  // ./data, last in the order
  CHECK(find_data_dir(exe, cwd) == cwd / "data");
  make_data_dir(tmp.path() / "data");  // <exe>/../data
  CHECK(find_data_dir(exe, cwd) == tmp.path() / "data");
  make_data_dir(exe / "data");  // <exe>/data, first
  CHECK(find_data_dir(exe, cwd) == exe / "data");

  SUBCASE("the one-argument form finds ./data") {
    TempDir other;
    const fs::path work = other.path() / "work";
    make_data_dir(work / "data");
    WorkingDir in_work(work);
    CHECK(find_data_dir(other.path() / "nowhere") == fs::current_path() / "data");
  }
}

TEST_CASE("data dir found under a Hangul path") {
  // The exe path of a Korean user often holds Hangul (C:\Users\<한글>\Downloads\...).
  TempDir tmp;
  const fs::path exe = tmp.path() / fs::path(u8"사용자") / fs::path(u8"시연판");
  fs::create_directories(exe);
  make_data_dir(exe / "data");
  const std::optional<fs::path> found = find_data_dir(exe, tmp.path());
  REQUIRE(found);
  CHECK(*found == exe / "data");
  CHECK(fs::is_regular_file(*found / "gravity" / "EGM2008_120.gfc"));
  // Messages show paths as UTF-8 (the screen text is UTF-8).
  CHECK(path_utf8(fs::path(u8"자료/사용자")) == bytes(u8"자료/사용자"));
  CHECK(path_utf8(*found).find(bytes(u8"사용자")) != std::string::npos);
}

TEST_CASE("mission reads the data folder under a Hangul path") {
  // The real gravity file in a Hangul folder: the path reaches the World's and the orbit
  // run's gravity loads without a narrow-string round trip (matters on Windows).
  TempDir tmp;
  const fs::path exe = tmp.path() / fs::path(u8"사용자") / fs::path(u8"시연판");
  fs::create_directories(exe / "data" / "gravity");
  fs::copy_file(fs::path(FTS_DATA_DIR) / "gravity" / "EGM2008_120.gfc", exe / "data" / "gravity" / "EGM2008_120.gfc");
  const std::optional<fs::path> data = find_data_dir(exe, tmp.path());
  REQUIRE(data);

  MissionInputs in;
  in.payload_kg = 10000;  // A cannot lift off: every planner flight fails at once (no flight)
  in.orbit_days = 1;
  MissionProgress p;
  std::atomic<bool> cancel{false};
  const MissionResult r = run_mission(in, *data, p, cancel);
  // Both gravity loads (the orbit's, before any computing, and the World's of the planner)
  // read the file: the run got as far as the plan, which reports its failure.
  CHECK(r.error_ko.find(bytes(u8"발사 전 계획이 실패")) != std::string::npos);
  CHECK(r.plan.flights > 0);
  CHECK(r.ascent.empty());

  // A missing file is reported with the Hangul path as UTF-8 text.
  fs::remove(exe / "data" / "gravity" / "EGM2008_120.gfc");
  const MissionResult missing = run_mission(in, *data, p, cancel);
  CHECK(missing.error_ko.find(bytes(u8"사용자")) != std::string::npos);
}

TEST_CASE("zero-size window skips drawing") {
  CHECK_FALSE(window_drawable(0, 600));
  CHECK_FALSE(window_drawable(800, 0));
  CHECK_FALSE(window_drawable(0, 0));
  CHECK_FALSE(window_drawable(-1, 600));
  CHECK(window_drawable(800, 600));
  CHECK(window_drawable(1, 1));
}

TEST_CASE("rocket defaults switch payload") {
  MissionInputs in;
  apply_rocket_defaults(in, RocketId::B, TargetKind::Elliptical);
  CHECK(in.rocket == RocketId::B);
  CHECK(in.kind == TargetKind::Elliptical);
  CHECK(in.payload_kg == 1500);

  apply_rocket_defaults(in, RocketId::B, TargetKind::Circular);
  CHECK(in.kind == TargetKind::Circular);
  CHECK(in.payload_kg == 5000);

  in.payload_kg = 420;
  apply_rocket_defaults(in, RocketId::A, TargetKind::Circular);
  CHECK(in.rocket == RocketId::A);
  CHECK(in.payload_kg == 300);
  apply_rocket_defaults(in, RocketId::A, TargetKind::Elliptical);
  CHECK(in.payload_kg == 300);

  // Only the rocket, the kind of target and the payload change.
  MissionInputs other;
  other.alt_km = 700;
  other.incl_deg = 97.5;
  other.orbit_days = 1826;
  apply_rocket_defaults(other, RocketId::B, TargetKind::Circular);
  CHECK(other.alt_km == 700);
  CHECK(other.incl_deg == 97.5);
  CHECK(other.orbit_days == 1826);
}

TEST_CASE("rocket defaults propose the gust base altitude of the rocket (decision 0006)") {
  MissionInputs in;
  CHECK(in.dist.gust_base_km == 8);  // rocket A's worst base altitude
  apply_rocket_defaults(in, RocketId::B, TargetKind::Circular);
  CHECK(in.dist.gust_base_km == 6);  // rocket B's
  in.dist.gust_base_km = 10;
  apply_rocket_defaults(in, RocketId::B, TargetKind::Elliptical);  // the same rocket: kept
  CHECK(in.dist.gust_base_km == 10);
  apply_rocket_defaults(in, RocketId::A, TargetKind::Elliptical);
  CHECK(in.dist.gust_base_km == 8);
}

TEST_CASE("remaining time is the linear estimate") {
  // remaining (maximum) = elapsed x (1 - fraction) / fraction
  REQUIRE(remaining_time_s(8.0, 0.38).has_value());
  CHECK(*remaining_time_s(8.0, 0.38) == doctest::Approx(8.0 * 0.62 / 0.38));
  CHECK(*remaining_time_s(30.0, 1.0) == 0.0);
  CHECK_FALSE(remaining_time_s(5.0, 0.0).has_value());  // nothing to extrapolate yet
  CHECK_FALSE(remaining_time_s(5.0, -0.1).has_value());
}

TEST_CASE("clock text") {
  CHECK(clock_text(0) == "0:00");
  CHECK(clock_text(8.0) == "0:08");
  CHECK(clock_text(13.05) == "0:13");
  CHECK(clock_text(59.9) == "0:59");
  CHECK(clock_text(600) == "10:00");
  CHECK(clock_text(3723) == "1:02:03");
  CHECK(clock_text(-3) == "0:00");
}

TEST_CASE("inclination range line is rounded inwards") {
  // The line reads "35.0° ~ 145.0°": a value read off it must pass check_mission_inputs, and
  // the bounds are tight (0.1° further out is rejected).
  CHECK(inclination_range_text(35.0) == "35.0° ~ 145.0°");
  CHECK(inclination_range_text(-35.0) == "35.0° ~ 145.0°");
  CHECK(inclination_range_text(35.04) == "35.1° ~ 144.9°");  // not "35.0° ~ 145.0°"
  CHECK(inclination_range_text(35.06) == "35.1° ~ 144.9°");
  CHECK(inclination_range_text(0.0) == "0.0° ~ 180.0°");
  CHECK(inclination_range_text(89.99) == "90.0° ~ 90.0°");

  const auto accepted = [](double lat, double incl) {
    MissionInputs in;
    in.site_lat_deg = lat;
    in.incl_deg = incl;
    return check_mission_inputs(in).find("경사각") == std::string::npos;
  };
  for (int k = -89999; k <= 89999; k += 7) {
    const double lat = k / 1000.0;
    const InclinationRange r = shown_inclination_range(lat);
    // The values as the user reads them off the line and types them.
    char lo[32], hi[32];
    std::snprintf(lo, sizeof lo, "%.1f", r.min_deg);
    std::snprintf(hi, sizeof hi, "%.1f", r.max_deg);
    const double typed_lo = std::strtod(lo, nullptr), typed_hi = std::strtod(hi, nullptr);
    INFO("lat " << lat << " shown " << lo << " ~ " << hi);
    CHECK(r.min_deg <= r.max_deg);
    CHECK(accepted(lat, typed_lo));
    CHECK(accepted(lat, typed_hi));
    CHECK_FALSE(accepted(lat, typed_lo - 0.1));  // tight: one step further out is rejected
    CHECK_FALSE(accepted(lat, typed_hi + 0.1));
  }
}

TEST_CASE("inclination message shows the same range") {
  MissionInputs in;
  in.site_lat_deg = 35.04;
  in.incl_deg = 35.0;
  // the values as entered (the fields show "%g"), the range as on the setup screen
  CHECK(check_mission_inputs(in) == "경사각 35°는 위도 35.04°에서 갈 수 없습니다 (갈 수 있는 범위: 35.1° ~ 144.9°).");
}

TEST_CASE("command line of the program (UTF-8 arguments)") {
  CommandLine c = parse_command_line({"FlightTestSim.exe"});
  CHECK(c.ok);
  CHECK_FALSE(c.demo_out.has_value());
  CHECK(c.rocket == RocketId::A);
  CHECK(c.mode == MissionMode::Launch);
  CHECK_FALSE(c.days.has_value());

  c = parse_command_line({"x", "--auto-demo", "결과 폴더/시연", "--rocket", "B", "--mode", "satellite", "--days", "3.5"});
  CHECK(c.ok);
  REQUIRE(c.demo_out.has_value());
  CHECK(path_utf8(*c.demo_out) == "결과 폴더/시연");  // Hangul kept (a narrow path would lose it on Windows)
  CHECK(c.rocket == RocketId::B);
  CHECK(c.mode == MissionMode::SatelliteOnly);
  REQUIRE(c.days.has_value());
  CHECK(*c.days == 3.5);

  for (const std::vector<std::string>& bad :
       {std::vector<std::string>{"x", "--rocket", "C"}, {"x", "--days", "0"}, {"x", "--days", "7306"},
        {"x", "--days", "3d"}, {"x", "--mode", "orbit"}, {"x", "--auto-demo"}, {"x", "--color", "red"}}) {
    CAPTURE(bad.back());
    c = parse_command_line(bad);
    CHECK_FALSE(c.ok);
    CHECK(c.usage.find("usage: FlightTestSim") != std::string::npos);
  }
  // a bad command line of an auto-demo run (CI) is reported on stderr, not in a dialog
  CHECK(parse_command_line({"x", "--auto-demo", "out", "--rocket", "C"}).auto_demo);
  CHECK_FALSE(parse_command_line({"x", "--rocket", "C"}).auto_demo);
  CHECK(parse_command_line({"x", "--auto-demo"}).auto_demo);
}
