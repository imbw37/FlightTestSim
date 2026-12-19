// The mission runner's labelling and classification on synthetic ascents (fast): event labels
// at the final cutoff, the outcome texts of every end, the orbit run's epoch, the CSV export.
#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <string>
#include <system_error>
#include <vector>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/ephemeris.hpp"
#include "fts/sim/mission.hpp"
#include "fts/sim/playback.hpp"
#include "fts/sim/result_csv.hpp"
#include "fts/sim/result_summary.hpp"
#include "fts/sim/world_config.hpp"
#include "fts/time_frames.hpp"

using namespace fts;
using namespace fts::sim;
namespace fs = std::filesystem;

namespace {
const std::string kData = FTS_DATA_DIR;

std::vector<std::string> labels_at(const std::vector<MissionEvent>& ev, double t) {
  std::vector<std::string> out;
  for (const MissionEvent& e : ev)
    if (e.t == t) out.push_back(e.label_ko);
  return out;
}

bool has(const std::vector<MissionEvent>& ev, const std::string& label) {
  return std::any_of(ev.begin(), ev.end(), [&](const MissionEvent& e) { return e.label_ko == label; });
}

// A circular 500 km, 51.6 deg state at the ascending node.
void circular_state(AscentRun& a) {
  const double r = 6378137.0 + 500e3, v = std::sqrt(c::GM_EARTH / r), i = 51.6 * c::DEG;
  a.r_cut = {r, 0, 0};
  a.v_cut = {0, v * std::cos(i), v * std::sin(i)};
}

AscentRun reached_two_burn() {
  AscentRun a;
  a.flown = true;
  a.outcome = GuidanceOutcome::Reached;
  a.n_stages = 2;
  a.events = {{0, "lift-off"},
              {155.1, "stage 1 burnout and separation"},
              {157.1, "stage 2 ignition"},
              {199.3, "fairing separation"},
              {409.8, "guidance cutoff (stage 2)"},
              {3134.3, "last stage re-ignition"},
              {3136.3, "guidance cutoff (stage 2)"},
              {3136.3, "final shutdown"}};
  a.t_cut = 3136.3;
  a.q_max = 30e3, a.t_q_max = 65.0;
  circular_state(a);
  return a;
}
}  // namespace

TEST_CASE("events: two-burn ascent") {
  const std::vector<MissionEvent> ev = mission_events(reached_two_burn());
  CHECK(labels_at(ev, 409.8) == std::vector<std::string>{"엔진 정지", "관성 비행"});
  CHECK(labels_at(ev, 3134.3) == std::vector<std::string>{"재점화"});
  CHECK(labels_at(ev, 3136.3) == std::vector<std::string>{"엔진 정지", "위성 분리"});
  CHECK(labels_at(ev, 65.0) == std::vector<std::string>{"최대 동압"});
  CHECK(std::is_sorted(ev.begin(), ev.end(), [](const MissionEvent& x, const MissionEvent& y) { return x.t < y.t; }));
}

TEST_CASE("events: target reached by a lower stage (review F1)") {
  // B, 1 kg, 160 km, inclination 0 from the equator (the review's case): d3 logs the cutoff, the
  // cut stage's separation and the end at the same time; stage 3 never ignites.
  AscentRun a;
  a.flown = true;
  a.outcome = GuidanceOutcome::Reached;
  a.n_stages = 3;
  a.last_stage_ignited = false;
  a.events = {{0, "lift-off"},
              {147.1, "stage 1 burnout and separation"},
              {149.1, "stage 2 ignition"},
              {222.089, "fairing separation"},
              {360.547, "guidance cutoff (stage 2)"},
              {360.547, "stage 2 burnout and separation"},
              {360.547, "final shutdown"}};
  a.t_cut = 360.547;
  circular_state(a);
  const std::vector<MissionEvent> ev = mission_events(a);
  CHECK(labels_at(ev, 360.547) == std::vector<std::string>{"엔진 정지", "위성 분리"});
  CHECK_FALSE(has(ev, "관성 비행"));
  CHECK_FALSE(has(ev, "엔진 정지 (연료 소진)"));
  CHECK_FALSE(has(ev, "2단 정지·분리"));
  // more same-time events between the cutoff and the end change nothing
  a.events.insert(a.events.begin() + 6, {360.547, "stage 2 burnout and separation"});
  CHECK(labels_at(mission_events(a), 360.547) == std::vector<std::string>{"엔진 정지", "위성 분리"});

  MissionInputs in;
  in.rocket = RocketId::B;
  MissionResult r;
  r.insertion = insertion_summary(in, a);
  const OutcomeText o = outcome_text(r);
  REQUIRE(o.notes.size() == 1);
  CHECK(o.notes[0] == "3단은 점화하지 않았습니다(아래 단에서 목표 도달).");
}

TEST_CASE("events: reduced two-burn ascent keeps the stage line before the coast") {
  AscentRun a;
  a.flown = true;
  a.outcome = GuidanceOutcome::Reached;
  a.n_stages = 3;
  a.events = {{0, "lift-off"},
              {400, "guidance cutoff (stage 2)"},
              {400, "stage 2 burnout and separation"},
              {3000, "stage 3 ignition (second burn)"},
              {3010, "guidance cutoff (stage 3)"},
              {3010, "final shutdown"}};
  a.t_cut = 3010;
  const std::vector<MissionEvent> ev = mission_events(a);
  CHECK(labels_at(ev, 400) == std::vector<std::string>{"엔진 정지", "2단 정지·분리", "관성 비행"});
  CHECK(labels_at(ev, 3000) == std::vector<std::string>{"3단 점화 (둘째 연소)"});
  CHECK(labels_at(ev, 3010) == std::vector<std::string>{"엔진 정지", "위성 분리"});
}

TEST_CASE("events and outcome texts of every end") {
  const MissionInputs in;
  std::set<std::string> headlines;
  auto result_of = [&](const AscentRun& a) {
    MissionResult r;
    r.events = mission_events(a);
    r.insertion = insertion_summary(in, a);
    headlines.insert(outcome_text(r).headline);
    return r;
  };

  const MissionResult reached = result_of(reached_two_burn());
  CHECK(reached.insertion.target_met);
  CHECK(outcome_text(reached).success);
  CHECK(element_rows(reached).size() == 5);

  AscentRun depleted = reached_two_burn();
  depleted.outcome = GuidanceOutcome::PropellantDepleted;
  depleted.events.resize(6);  // no second cutoff: the burn ends at depletion
  depleted.events.push_back({3135.0, "final shutdown"});
  depleted.t_cut = 3135.0;
  const MissionResult rd = result_of(depleted);
  CHECK(labels_at(rd.events, 3135.0) == std::vector<std::string>{"엔진 정지 (연료 소진)", "비행 종료(목표 미달)"});
  CHECK(outcome_text(rd).headline.find("연료가 떨어져") != std::string::npos);
  CHECK(outcome_text(rd).headline.find("근지점 500.000 km") != std::string::npos);  // the orbit it was left in

  AscentRun failed = reached_two_burn();
  failed.outcome = GuidanceOutcome::GuidanceFailed;
  failed.failure_ko = "엔진 정지 늦음";
  const MissionResult rf = result_of(failed);
  CHECK(outcome_text(rf).headline == "목표 미달: 유도가 실패했습니다 (엔진 정지 늦음).");
  CHECK(has(rf.events, "비행 종료(목표 미달)"));
  CHECK_FALSE(has(rf.events, "위성 분리"));

  AscentRun ground;
  ground.flown = true;
  ground.outcome = GuidanceOutcome::GroundContact;
  ground.n_stages = 2;
  ground.events = {{0, "lift-off"}};
  ground.t_cut = 12.0;
  ground.r_cut = {6378137.0 - 5, 0, 0};
  const MissionResult rg = result_of(ground);
  CHECK(labels_at(rg.events, 12.0) == std::vector<std::string>{"지면 충돌"});
  CHECK(std::isnan(rg.insertion.perigee_km));
  CHECK(element_rows(rg).empty());
  CHECK(outcome_text(rg).headline.find("지면에 닿아") != std::string::npos);

  AscentRun nan;
  nan.flown = true;
  nan.outcome = GuidanceOutcome::NotFinite;
  nan.n_stages = 2;
  nan.events = {{0, "lift-off"}, {80.5, "state not finite: flight stopped"}};
  nan.t_cut = 80.5;
  nan.r_cut = {std::nan(""), 0, 0};
  const MissionResult rn = result_of(nan);
  CHECK(labels_at(rn.events, 80.5) == std::vector<std::string>{"계산 중단 (상태값 이상)"});
  CHECK(element_rows(rn).empty());
  CHECK(outcome_text(rn).headline.find("발산") != std::string::npos);

  AscentRun unfinished = reached_two_burn();
  unfinished.outcome = GuidanceOutcome::Unfinished;
  const MissionResult ru = result_of(unfinished);
  CHECK(outcome_text(ru).headline.find("유도가 끝나지 못한") != std::string::npos);

  MissionResult plan_failed;
  plan_failed.error_ko = "발사 전 계획이 실패해 비행하지 않았습니다: 지면에 닿았습니다 (ground)";
  headlines.insert(outcome_text(plan_failed).headline);

  CHECK(headlines.size() == 7);  // reached, depleted, failed, ground, non-finite, unfinished, plan
  // "유도가 끝나지 못한" only where it is true
  int unfinished_texts = 0;
  for (const std::string& h : headlines) unfinished_texts += h.find("끝나지 못") != std::string::npos;
  CHECK(unfinished_texts == 1);
}

TEST_CASE("orbit run uses the epoch of the mission's world (review F5a)") {
  MissionInputs in;
  in.site_lon_deg = 127.0;  // not 0: a default epoch would give another Earth angle
  in.month = 7, in.day = 15, in.local_solar_hour = 6.5;
  const fs::path file = fs::path(kData) / "gravity" / "EGM2008_120.gfc";
  const d3::World world(world_config(in, file));
  AscentRun a = reached_two_burn();
  const OrbitScenario sc = orbit_scenario(in, world, a);
  CHECK(sc.t0 == a.t_cut);
  CHECK(sc.initial.r.x == a.r_cut.x);
  const Ephemeris eph(sc.epoch);  // as run_orbit builds it
  const double t = a.t_cut;
  CHECK(eph.earth_rotation_angle(t) == world.earth_angle(t));
  const Vec3 s1 = eph.sun_position(t), s2 = world.ephemeris().sun_position(t);
  CHECK(s1.x == s2.x);
  CHECK(s1.y == s2.y);
  CHECK(s1.z == s2.z);
  // the check can fail: the experiment's default world (longitude 0, 21 March noon) differs
  const Ephemeris other(make_world_epoch({3, 21, 12.0, 0.0}));
  CHECK(std::fabs(other.earth_rotation_angle(t) - world.earth_angle(t)) > 1e-3);
}

TEST_CASE("CSV export writes and re-reads (Hangul folder)") {
  MissionInputs in;
  in.launch = LaunchSolution::South;
  MissionResult r;
  const AscentRun a = reached_two_burn();
  r.events = mission_events(a);
  r.insertion = insertion_summary(in, a);
  r.plan.ok = true;
  r.plan.flights = 24;
  r.plan.kick_deg = 2.7112668103569257;
  for (int k = 0; k < 5; ++k) {
    AscentSample s;
    s.t = 0.1 * k;
    s.r = {6378137.0 + k, 1.0 / 3.0, 0};
    s.alt_km = 0.001f * static_cast<float>(k);
    s.prop_kg = 1000.0f;
    s.gimbal_deg = 0.25f;
    // angle of attack: a value in the first three samples, none (NaN) after them, as from the
    // fairing separation on (ascent.hpp)
    s.alpha_deg = k < 3 ? 1.5f + static_cast<float>(k) : std::numeric_limits<float>::quiet_NaN();
    r.ascent.push_back(s);
  }
  r.orbit.snapshots = {{3136.3, {a.r_cut, a.v_cut}}, {3736.3, {a.r_cut, a.v_cut}}};
  r.orbit.daily = {{1, 508.4, 499.9, 506.6, 6878.1, 0.0005, 51.6, 322.25, 70.0},
                   {2, 508.3, 499.8, 506.5, 6878.0, 0.0006, 51.7, 725.5, 71.0},    // unwrapped node: 725.5 -> 5.5
                   {3, 508.2, 499.7, 506.4, 6877.9, 0.0007, 51.8, -10.25, 72.0}};  // -10.25 -> 349.75
  // distinct values in every summary row (a swapped row or a unit slip must show)
  r.insertion.target_a_km = 6878.125;
  r.insertion.a_km = 6878.25;
  r.insertion.da_m = 125.0;
  r.insertion.target_e = 0.015625;
  r.insertion.e = 0.03125;
  r.insertion.de = 0.0078125;
  r.insertion.target_incl_deg = 51.5;
  r.insertion.incl_deg = 51.75;
  r.insertion.di_deg = 0.25;
  r.insertion.perigee_km = 499.5;
  r.insertion.apogee_km = 500.5;
  r.insertion.remaining_last_kg = 191.5;
  r.insertion.remaining_kg = 192.25;
  r.insertion.a_ok = true;
  r.insertion.e_ok = false;
  r.insertion.i_ok = false;

  const fs::path dir = fs::temp_directory_path() / fs::path(u8"fts 결과 저장 시험") / "result_20261214_120000";
  std::error_code ec;
  fs::remove_all(dir.parent_path(), ec);
  REQUIRE(write_result_csv(r, in, dir) == "");
  auto read = [&](const char* name) {
    std::ifstream f(dir / name, std::ios::binary);
    REQUIRE(f.good());
    return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
  };
  auto lines = [](const std::string& s) {
    std::vector<std::string> out;
    std::size_t p = 0;
    while (p < s.size()) {
      const std::size_t e = s.find("\r\n", p);
      out.push_back(s.substr(p, e - p));
      if (e == std::string::npos) break;
      p = e + 2;
    }
    return out;
  };
  for (const char* name : {kCsvSummary, kCsvEvents, kCsvAscent, kCsvOrbit, kCsvDaily}) {
    CAPTURE(std::string(name));
    CHECK(read(name).rfind("\xEF\xBB\xBF", 0) == 0);  // BOM
  }
  const std::vector<std::string> asc = lines(read(kCsvAscent));
  REQUIRE(asc.size() == 1 + r.ascent.size());
  CHECK(asc[0].find("시각 [s]") != std::string::npos);
  CHECK(asc[2].rfind("0.10000000000000001,6378138,0.33333333333333331,0,", 0) == 0);
  {  // the angle of attack column: the value, or an empty cell where there is none
    auto cells = [](const std::string& line) {
      std::vector<std::string> out(1);
      for (char ch : line) {
        if (ch == ',') out.emplace_back();
        else out.back() += ch;
      }
      return out;
    };
    const std::vector<std::string> head = cells(asc[0]);
    REQUIRE(head.size() == 20);
    CHECK(head[16] == "받음각 [°]");
    CHECK(head[17] == "짐벌각 [°]");
    for (std::size_t k = 0; k < r.ascent.size(); ++k) {
      CAPTURE(k);
      const std::vector<std::string> row = cells(asc[1 + k]);
      REQUIRE(row.size() == 20);
      const std::string want = k == 0 ? "1.5000" : k == 1 ? "2.5000" : k == 2 ? "3.5000" : "";
      CHECK(row[16] == want);
      CHECK(row[15] == "0.0000");  // the neighbours stay in their columns
      CHECK(row[17] == "0.2500");
      CHECK(row[19] == "1");
    }
  }
  CHECK(lines(read(kCsvEvents)).size() == 1 + r.events.size());
  CHECK(lines(read(kCsvEvents)).back() == "3136.300,\"위성 분리\"");
  CHECK(lines(read(kCsvOrbit)).size() == 3);
  const std::vector<std::string> daily = lines(read(kCsvDaily));
  REQUIRE(daily.size() == 4);
  CHECK(daily[1] == "1,508.4000,499.9000,506.6000,6878.1000,0.00050000,51.600000,322.250000,70.00");
  CHECK(daily[2] == "2,508.3000,499.8000,506.5000,6878.0000,0.00060000,51.700000,5.500000,71.00");
  CHECK(daily[3] == "3,508.2000,499.7000,506.4000,6877.9000,0.00070000,51.800000,349.750000,72.00");
  const std::string summary = read(kCsvSummary);
  CHECK(summary.find("\"기울이기 각\",2.7112668103569257,\"°\"") != std::string::npos);
  CHECK(summary.find("\"계획 비행 수\",24,\"회\"") != std::string::npos);
  CHECK(summary.find("\"반장축 판정(1 km)\",\"기준 안\"") != std::string::npos);
  CHECK(summary.find("\"발사 방향 해\",\"남쪽\"") != std::string::npos);  // the input, not the default
  CHECK(summary.find("\"외란\",\"꺼짐\",") != std::string::npos);
  for (const char* row : {"\"반장축 목표\",6878.125,\"km\"", "\"반장축\",6878.25,\"km\"", "\"반장축 차이\",125,\"m\"",
                          "\"이심률 목표\",0.015625,", "\"이심률\",0.03125,", "\"이심률 차이\",0.0078125,",
                          "\"이심률 판정(0.001)\",\"기준 밖\"", "\"경사각 목표\",51.5,\"°\"", "\"경사각\",51.75,\"°\"",
                          "\"경사각 차이\",0.25,\"°\"", "\"경사각 판정(0.01°)\",\"기준 밖\"",
                          "\"근지점 고도(적도 반지름 기준)\",499.5,\"km\"", "\"원지점 고도(적도 반지름 기준)\",500.5,\"km\"",
                          "\"남은 추진제(마지막 단)\",191.5,\"kg\"",
                          "\"남은 추진제(정지한 단과 그 위 단 합계)\",192.25,\"kg\""}) {
    CAPTURE(std::string(row));
    CHECK(summary.find(row) != std::string::npos);
  }
  CHECK(result_folder_name(2026, 12, 14, 9, 5, 7) == "result_20261214_090507");
  fs::remove_all(dir.parent_path(), ec);
}

TEST_CASE("CSV export of a satellite-only result: no ascent file") {
  MissionInputs in;
  in.mode = MissionMode::SatelliteOnly;
  in.sat = {450.0, 820.5, 97.4, 33.25, 271.0, 12.5};
  MissionResult r;
  r.mode = MissionMode::SatelliteOnly;
  const State6 s0 = elements_to_rv({c::WGS84_A + 600e3, 0.01, 1.7, 0.5, 4.7, 0.2}, c::GM_EARTH);
  r.orbit.snapshots = {{0.0, s0}, {600.0, s0}};
  r.orbit.end_time = 600.0;
  r.events = {{0.0, "궤도 계산 시작"}};
  const fs::path dir = fs::temp_directory_path() / fs::path(u8"fts 위성만 계산 시험") / "result_20261219_120000";
  std::error_code ec;
  fs::remove_all(dir.parent_path(), ec);
  REQUIRE(write_result_csv(r, in, dir) == "");
  CHECK_FALSE(fs::exists(dir / kCsvAscent));
  for (const char* name : {kCsvSummary, kCsvEvents, kCsvOrbit, kCsvDaily}) CHECK(fs::exists(dir / name));
  std::ifstream f(dir / kCsvSummary, std::ios::binary);
  const std::string summary((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
  CHECK(summary.find("\"계산 모드\",\"위성만 계산\",") != std::string::npos);
  CHECK(summary.find("\"근지점 고도(적도 반지름 기준)\",450,\"km\"") != std::string::npos);
  CHECK(summary.find("\"원지점 고도(적도 반지름 기준)\",820.5,\"km\"") != std::string::npos);
  CHECK(summary.find("\"평균 근점 이각\",12.5,\"°\"") != std::string::npos);
  CHECK(summary.find("\"그리니치 기준 지방 태양시\",12,\"시\"") != std::string::npos);
  CHECK(summary.find("로켓") == std::string::npos);  // no rocket rows
  CHECK(summary.find("외란") == std::string::npos);
  CHECK(summary.find("\"결과\",\"입력한 궤도에서 위성의 궤도를 계산했습니다.\"") != std::string::npos);
  f.close();
  fs::remove_all(dir.parent_path(), ec);
}

TEST_CASE("graph images of a result (saved with the CSV files)") {
  MissionResult launch;
  launch.ascent.resize(2);
  launch.orbit.snapshots.resize(2);
  std::vector<GraphImage> g = graph_images(launch);
  REQUIRE(g.size() == 2);
  CHECK(g[0].phase == Phase::Ascent);
  CHECK(std::string(g[0].file) == "graphs_ascent.png");
  CHECK(g[1].phase == Phase::Orbit);
  CHECK(std::string(g[1].file) == "graphs_orbit.png");

  MissionResult crashed = launch;  // ground contact: no orbit run
  crashed.orbit.snapshots.clear();
  g = graph_images(crashed);
  REQUIRE(g.size() == 1);
  CHECK(g[0].phase == Phase::Ascent);

  MissionResult sat;  // satellite-only mode: no ascent
  sat.mode = MissionMode::SatelliteOnly;
  sat.orbit.snapshots.resize(2);
  g = graph_images(sat);
  REQUIRE(g.size() == 1);
  CHECK(g[0].phase == Phase::Orbit);

  CHECK(graph_images(MissionResult{}).empty());
}

TEST_CASE("summary: a perigee below the surface says so") {
  CHECK(below_surface_note(150.0).empty());
  CHECK(below_surface_note(0.0).empty());
  CHECK(below_surface_note(-6354.1) == " (지표 아래: 궤도가 지구와 만남)");
}

TEST_CASE("summary: the disturbances in one line") {
  DisturbanceInputs d;
  CHECK(disturbance_text(d) == "꺼짐");
  d.misalign_deg = 0.3;  // values of a switched-off disturbance are not shown
  CHECK(disturbance_text(d) == "꺼짐");
  d.misalign_on = true, d.misalign_az_deg = 270;
  CHECK(disturbance_text(d) == "추력 비정렬 0.3°(방위 270°)");
  d.sep_rate_on = true, d.sep_pitch_dps = 2, d.sep_yaw_dps = -2;
  d.gust = GustModel::Model1997, d.gust_size_m = 300, d.gust_base_km = 8, d.gust_dir_deg = 90;
  CHECK(disturbance_text(d) ==
        "추력 비정렬 0.3°(방위 270°) · 분리 각속도 피치 2°/s, 요 -2°/s · 돌풍 1997 모형 반폭 300 m, 바닥 8 km, 방향 90°");
  d.misalign_on = false, d.sep_rate_on = false, d.gust = GustModel::Classical, d.gust_size_m = 60;
  CHECK(disturbance_text(d) == "돌풍 고전 모형 두께 60 m, 바닥 8 km, 방향 90°");
}

TEST_CASE("summary: a difference that rounds to zero carries no sign") {
  MissionResult r;
  r.insertion.outcome = GuidanceOutcome::Reached;
  r.insertion.da_m = -0.0004;
  r.insertion.de = -4e-7;
  r.insertion.di_deg = 4e-6;
  std::vector<SummaryRow> rows = element_rows(r);
  REQUIRE(rows.size() == 5);
  CHECK(rows[0].diff == "0.000 m");
  CHECK(rows[1].diff == "0.000000");
  CHECK(rows[2].diff == "0.00000°");
  // one unit in the last shown place keeps its sign
  r.insertion.da_m = -0.0006;
  r.insertion.de = 6e-7;
  r.insertion.di_deg = -6e-6;
  rows = element_rows(r);
  CHECK(rows[0].diff == "-0.001 m");
  CHECK(rows[1].diff == "+0.000001");
  CHECK(rows[2].diff == "-0.00001°");
}
