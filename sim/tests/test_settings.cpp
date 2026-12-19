#include <doctest/doctest.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <system_error>
#include <limits>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

#include "fts/sim/app_logic.hpp"
#include "fts/sim/input_check.hpp"
#include "fts/sim/settings_json.hpp"

using namespace fts::sim;

namespace {

// Every field set to a value other than its default, in both modes' parts.
MissionInputs unusual_inputs() {
  MissionInputs in;
  in.mode = MissionMode::Launch;
  in.sat = {450.125, 820.5, 97.4, -33.25, 271.0, 12.5};
  in.rocket = RocketId::B;
  in.payload_kg = 1234.5678;
  in.site_lat_deg = -12.345678901234567, in.site_lon_deg = 135.1;
  in.month = 11, in.day = 30, in.local_solar_hour = 23.983333333333334;
  in.kind = TargetKind::Elliptical;
  in.alt_km = 650, in.perigee_km = 260.1, in.apogee_km = 35786, in.incl_deg = 28.5;
  in.launch = LaunchSolution::South;
  in.drag_bc = 0.0225, in.srp_bc = 0.0131;
  in.solar = {72.5, 210.0, 0.36363636363636365, 9.0};
  in.orbit_days = 1826;
  in.dist.misalign_on = true, in.dist.misalign_deg = 0.25, in.dist.misalign_az_deg = 270;
  in.dist.sep_rate_on = true, in.dist.sep_pitch_dps = -1.5, in.dist.sep_yaw_dps = 2;
  in.dist.gust = GustModel::Classical, in.dist.gust_size_m = 120, in.dist.gust_base_km = 6, in.dist.gust_dir_deg = 180;
  return in;
}

bool same(double a, double b) { return std::memcmp(&a, &b, sizeof a) == 0; }

void check_same(const MissionInputs& a, const MissionInputs& b) {
  CHECK(a.mode == b.mode);
  CHECK(same(a.sat.perigee_km, b.sat.perigee_km));
  CHECK(same(a.sat.apogee_km, b.sat.apogee_km));
  CHECK(same(a.sat.incl_deg, b.sat.incl_deg));
  CHECK(same(a.sat.raan_deg, b.sat.raan_deg));
  CHECK(same(a.sat.argp_deg, b.sat.argp_deg));
  CHECK(same(a.sat.mean_anomaly_deg, b.sat.mean_anomaly_deg));
  CHECK(a.rocket == b.rocket);
  CHECK(same(a.payload_kg, b.payload_kg));
  CHECK(same(a.site_lat_deg, b.site_lat_deg));
  CHECK(same(a.site_lon_deg, b.site_lon_deg));
  CHECK(a.month == b.month);
  CHECK(a.day == b.day);
  CHECK(same(a.local_solar_hour, b.local_solar_hour));
  CHECK(a.kind == b.kind);
  CHECK(same(a.alt_km, b.alt_km));
  CHECK(same(a.perigee_km, b.perigee_km));
  CHECK(same(a.apogee_km, b.apogee_km));
  CHECK(same(a.incl_deg, b.incl_deg));
  CHECK(a.launch == b.launch);
  CHECK(same(a.drag_bc, b.drag_bc));
  CHECK(same(a.srp_bc, b.srp_bc));
  CHECK(same(a.solar.f_min, b.solar.f_min));
  CHECK(same(a.solar.f_max, b.solar.f_max));
  CHECK(same(a.solar.phase0, b.solar.phase0));
  CHECK(same(a.solar.ap, b.solar.ap));
  CHECK(same(a.orbit_days, b.orbit_days));
  CHECK(a.dist.misalign_on == b.dist.misalign_on);
  CHECK(same(a.dist.misalign_deg, b.dist.misalign_deg));
  CHECK(same(a.dist.misalign_az_deg, b.dist.misalign_az_deg));
  CHECK(a.dist.sep_rate_on == b.dist.sep_rate_on);
  CHECK(same(a.dist.sep_pitch_dps, b.dist.sep_pitch_dps));
  CHECK(same(a.dist.sep_yaw_dps, b.dist.sep_yaw_dps));
  CHECK(a.dist.gust == b.dist.gust);
  CHECK(same(a.dist.gust_size_m, b.dist.gust_size_m));
  CHECK(same(a.dist.gust_base_km, b.dist.gust_base_km));
  CHECK(same(a.dist.gust_dir_deg, b.dist.gust_dir_deg));
}

std::optional<MissionInputs> load(const std::string& text, std::string* err) { return settings_from_json(text, err); }

}  // namespace

TEST_CASE("settings round trip: every field to the bit") {
  MissionInputs in = unusual_inputs();
  REQUIRE(validate_inputs(in).empty());
  std::string err = "x";
  std::optional<MissionInputs> back = load(settings_to_json(in), &err);
  REQUIRE(back.has_value());
  CHECK(err.empty());
  check_same(in, *back);

  in.mode = MissionMode::SatelliteOnly;  // the other mode, the other gust model
  in.dist.gust = GustModel::Model1997, in.dist.gust_size_m = 150;
  back = load(settings_to_json(in), &err);
  REQUIRE(back.has_value());
  check_same(in, *back);

  CHECK(nlohmann::json::parse(settings_to_json(MissionInputs{})).at("format") == 1);
}

TEST_CASE("settings rejects a file it cannot use, with the reason in Korean") {
  const nlohmann::json good = nlohmann::json::parse(settings_to_json(unusual_inputs()));
  std::string err;
  auto rejects = [&](const std::string& text, const std::string& want) {
    err.clear();
    CHECK_FALSE(load(text, &err).has_value());
    CHECK(err == want);
  };
  rejects("{ not json", "설정 파일을 읽지 못했습니다: JSON 형식이 아닙니다.");
  rejects("[1, 2]", "설정 파일을 읽지 못했습니다: JSON 객체가 아닙니다.");
  nlohmann::json j = good;
  j["format"] = 2;
  rejects(j.dump(), "설정 파일의 형식 번호(2)를 모릅니다. 이 프로그램은 형식 1을 읽습니다.");
  j = good;
  j.erase("payload_kg");
  rejects(j.dump(), "설정 파일에 빠진 항목이 있습니다: payload_kg");
  j = good;
  j["wind_speed"] = 3;
  rejects(j.dump(), "설정 파일에 모르는 항목이 있습니다: wind_speed");
  j = good;
  j["payload_kg"] = "heavy";
  rejects(j.dump(), "설정 파일의 항목 payload_kg: 숫자여야 합니다.");
  j = good;
  j["month"] = 3.5;
  rejects(j.dump(), "설정 파일의 항목 month: 정수여야 합니다.");
  j = good;
  j["rocket"] = "C";
  rejects(j.dump(), "설정 파일의 항목 rocket: 모르는 값 \"C\"입니다.");
  j = good;
  j["misalign_on"] = 1;
  rejects(j.dump(), "설정 파일의 항목 misalign_on: true나 false여야 합니다.");
  j = good;
  j["misalign_deg"] = 0.5;  // a value the mission would refuse to start with
  rejects(j.dump(), "불러온 설정으로는 계산을 시작할 수 없습니다: 추력 비정렬 0.5°는 확인한 범위(0 ~ 0.40°) 밖입니다.");

  // a null error pointer is allowed
  CHECK_FALSE(load("{", nullptr).has_value());
}

TEST_CASE("settings file names and the settings folder (Hangul names)") {
  CHECK(check_settings_name("A 500km 기본").empty());
  CHECK(check_settings_name("") == "설정 이름을 적으십시오.");
  CHECK(check_settings_name("   ") == "설정 이름을 적으십시오.");
  for (const char* bad : {"a/b", "a\\b", "a:b", "a*b", "a?b", "a\"b", "a<b", "a>b", "a|b", "끝.", "끝 "}) {
    CAPTURE(std::string(bad));
    CHECK(check_settings_name(bad) == "설정 이름에 쓸 수 없는 글자가 있습니다 (\\ / : * ? \" < > |, 끝의 점이나 빈칸).");
  }
  CHECK_FALSE(check_settings_name(std::string(201, 'a')).empty());

  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / utf8_path("fts 설정 시험") / "settings";
  std::error_code ec;
  fs::remove_all(dir.parent_path(), ec);
  CHECK(list_settings(dir).empty());  // no folder yet
  fs::create_directories(dir);
  for (const char* name : {"나중 것", "A 기본", "b"}) std::ofstream(dir / utf8_path(std::string(name) + ".json")) << "{}";
  std::ofstream(dir / "notes.txt") << "x";
  fs::create_directories(dir / "sub.json");
  const std::vector<std::string> names = list_settings(dir);
  REQUIRE(names.size() == 3);  // .json files only, sorted
  CHECK(names[0] == "A 기본");
  CHECK(names[1] == "b");
  CHECK(names[2] == "나중 것");
  CHECK(path_utf8(utf8_path("나중 것.json")) == "나중 것.json");
  fs::remove_all(dir.parent_path(), ec);
}
