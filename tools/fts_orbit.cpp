// fts_orbit <scenario.json> --out <dir> [--data <dir>]
// Default data dir: <executable dir>/data, falling back to ./data if that is missing.
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include <nlohmann/json.hpp>

#include "fts/gravity.hpp"
#include "fts/orbit_mission.hpp"
#include "fts/results_csv.hpp"
#include "fts/scenario_json.hpp"

namespace fs = std::filesystem;

namespace {
int usage() {
  std::cerr << "사용법: fts_orbit <scenario.json> --out <폴더> [--data <폴더>]\n";
  return 2;
}
}  // namespace

int main(int argc, char** argv) {
  std::string scenario_path, out_dir, data_dir;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--out" && i + 1 < argc) {
      out_dir = argv[++i];
    } else if (a == "--data" && i + 1 < argc) {
      data_dir = argv[++i];
    } else if (!a.empty() && a[0] == '-') {
      return usage();
    } else if (scenario_path.empty()) {
      scenario_path = a;
    } else {
      return usage();
    }
  }
  if (scenario_path.empty() || out_dir.empty()) return usage();

  try {
    if (data_dir.empty()) {
      fs::path exe_data = fs::absolute(fs::path(argv[0])).parent_path() / "data";
      data_dir = fs::exists(exe_data) ? exe_data.string() : std::string("data");
    }

    std::ifstream in(scenario_path);
    if (!in) throw std::runtime_error("시나리오 파일을 열 수 없습니다: " + scenario_path);
    nlohmann::json j = nlohmann::json::parse(in);
    fts::OrbitScenario sc = fts::scenario_from_json(j);

    fts::GravityField gravity = fts::GravityField::load_gfc(
        (fs::path(data_dir) / "gravity" / "EGM2008_120.gfc").string(), sc.gravity_degree);

    int last_pct = -1;
    auto progress = [&](double fraction, double) {
      int pct = static_cast<int>(fraction * 100.0);
      if (pct > 100) pct = 100;
      if (pct > last_pct) {
        last_pct = pct;
        std::cout << "진행 " << pct << "%\n" << std::flush;
      }
    };

    auto t0 = std::chrono::steady_clock::now();  // reporting only
    fts::OrbitResult res = fts::run_orbit(sc, gravity, progress);
    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    fs::create_directories(out_dir);
    {
      std::ofstream f(fs::path(out_dir) / "daily.csv", std::ios::binary);
      fts::write_daily_csv(res.daily, f);
      if (!f) throw std::runtime_error("daily.csv 를 쓸 수 없습니다");
    }
    {
      std::ofstream f(fs::path(out_dir) / "snapshots.csv", std::ios::binary);
      fts::write_snapshots_csv(res.snapshots, f);
      if (!f) throw std::runtime_error("snapshots.csv 를 쓸 수 없습니다");
    }
    {
      char buf[256];
      std::ofstream f(fs::path(out_dir) / "summary.txt", std::ios::binary);
      f << "재진입: " << (res.reentered ? "예" : "아니오") << '\n';
      std::snprintf(buf, sizeof buf, "종료 시점: %.3f 일\n", res.end_time / 86400.0);
      f << buf;
      std::snprintf(buf, sizeof buf, "계산 시간: %.1f 초\n", wall);
      f << buf;
      f << "힘 계산 횟수: " << res.stats.evaluations << '\n';
      if (!f) throw std::runtime_error("summary.txt 를 쓸 수 없습니다");
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "오류: " << e.what() << '\n';
    return 1;
  }
}
