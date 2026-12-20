// fts_validate_orbit <case.json> --out <dir> [--data <dir>]
// Runs run_orbit (the product's orbit calculation) from a Cartesian start state and a given
// world epoch, and writes every snapshot with the Earth angle and the Sun and Moon positions.
// Case 1 of the real-data validation (LAGEOS-1, 7 days). Time 0 is the start state's time.
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "fts/ephemeris.hpp"
#include "fts/gravity.hpp"
#include "fts/orbit_mission.hpp"

namespace fs = std::filesystem;
using nlohmann::json;

namespace {

const json& field(const json& j, const std::string& key) {
  auto it = j.find(key);
  if (it == j.end()) throw std::invalid_argument("항목이 없습니다: " + key);
  return *it;
}

double num(const json& j, const std::string& key) {
  const json& v = field(j, key);
  if (!v.is_number()) throw std::invalid_argument("숫자여야 합니다: " + key);
  return v.get<double>();
}

fts::Vec3 vec(const json& j, const std::string& key) {
  const json& v = field(j, key);
  if (!v.is_array() || v.size() != 3) throw std::invalid_argument("숫자 3개의 배열이어야 합니다: " + key);
  return {v[0].get<double>(), v[1].get<double>(), v[2].get<double>()};
}

}  // namespace

int main(int argc, char** argv) {
  std::string case_path, out_dir, data_dir = FTS_DATA_DIR;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--out" && i + 1 < argc) out_dir = argv[++i];
    else if (a == "--data" && i + 1 < argc) data_dir = argv[++i];
    else if (case_path.empty() && !a.empty() && a[0] != '-') case_path = a;
    else {
      std::cerr << "사용법: fts_validate_orbit <case.json> --out <폴더> [--data <폴더>]\n";
      return 2;
    }
  }
  if (case_path.empty() || out_dir.empty()) {
    std::cerr << "사용법: fts_validate_orbit <case.json> --out <폴더> [--data <폴더>]\n";
    return 2;
  }
  try {
    std::ifstream in(case_path);
    if (!in) throw std::runtime_error("case 파일을 열 수 없습니다: " + case_path);
    const json j = json::parse(in);

    fts::OrbitScenario sc;
    const json ini = field(j, "initial");
    sc.initial = fts::State6{vec(ini, "r_m"), vec(ini, "v_mps")};
    sc.t0 = 0;
    const json ep = field(j, "epoch");
    sc.epoch = fts::WorldEpoch{num(ep, "sun_lon0_rad"), num(ep, "theta0_rad"), num(ep, "moon_days0")};
    const json sat = field(j, "sat");
    sc.sat = fts::SatelliteParams{num(sat, "drag_bc"), num(sat, "srp_bc")};
    sc.gravity_degree = static_cast<int>(num(j, "gravity_degree"));
    sc.max_days = num(j, "days");
    sc.snapshot_interval = num(j, "interval_s");
    const json fo = field(j, "forces");
    sc.third_body = field(fo, "third_body").get<bool>();
    sc.srp = field(fo, "srp").get<bool>();

    const fts::GravityField grav = fts::GravityField::load_gfc(
        (fs::path(data_dir) / "gravity" / "EGM2008_120.gfc").string(), sc.gravity_degree);

    const auto w0 = std::chrono::steady_clock::now();
    const fts::OrbitResult res = fts::run_orbit(sc, grav);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();

    fs::create_directories(out_dir);
    const fts::Ephemeris eph(sc.epoch);
    {
      std::ofstream f(fs::path(out_dir) / "orbit.csv", std::ios::binary);
      if (!f) throw std::runtime_error("orbit.csv 를 쓸 수 없습니다");
      f << "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,theta_rad,sun_x_m,sun_y_m,sun_z_m,moon_x_m,moon_y_m,moon_z_m\n";
      char buf[512];
      for (const auto& s : res.snapshots) {
        const fts::Vec3 sun = eph.sun_position(s.t), moon = eph.moon_position(s.t);
        std::snprintf(buf, sizeof buf,
                      "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                      s.t, s.s.r.x, s.s.r.y, s.s.r.z, s.s.v.x, s.s.v.y, s.s.v.z,
                      eph.earth_rotation_angle(s.t), sun.x, sun.y, sun.z, moon.x, moon.y, moon.z);
        f << buf;
      }
    }
    {
      json r = {{"evaluations", res.stats.evaluations}, {"accepted", res.stats.accepted},
                {"rejected", res.stats.rejected}, {"wall_s", wall}, {"rows", res.snapshots.size()},
                {"reentered", res.reentered}};
      std::ofstream f(fs::path(out_dir) / "run.json", std::ios::binary);
      f << r.dump(2) << '\n';
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "오류: " << e.what() << '\n';
    return 1;
  }
}
