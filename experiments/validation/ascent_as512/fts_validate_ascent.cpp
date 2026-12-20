// fts_validate_ascent <saturn_v.json> --out <dir> [--data <dir>] [--scan-lo DEG --scan-hi DEG]
// Case 4 of the real-data validation: the product's 3DOF pre-launch planning (the same settings
// functions as the app: product_settings, baseline_plan_config) for a vehicle and target given
// in a JSON file, without the app's input checks. The launch-direction solution nearest to the
// reference azimuth is planned. The best plan is flown once more with the state record on and
// checked to be identical. --scan-lo/--scan-hi widen the theta_k search (labelled diagnostic run).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "fts/constants.hpp"
#include "baseline.hpp"
#include "environment.hpp"
#include "planner.hpp"
#include "world.hpp"

namespace fs = std::filesystem;
using nlohmann::json;
using namespace fts;

namespace {
constexpr double kDeg = 3.14159265358979323846 / 180.0;

double num(const json& j, const char* key) {
  auto it = j.find(key);
  if (it == j.end() || !it->is_number()) throw std::invalid_argument(std::string("숫자 항목이 없습니다: ") + key);
  return it->get<double>();
}

const json& obj(const json& j, const char* key) {
  auto it = j.find(key);
  if (it == j.end() || !it->is_object()) throw std::invalid_argument(std::string("객체 항목이 없습니다: ") + key);
  return *it;
}

d3::VehicleSpec vehicle_from(const json& jv) {
  d3::VehicleSpec v;
  v.name = jv.value("name", std::string("validation"));
  v.diameter = num(jv, "diameter_m");
  v.fairing_length = num(jv, "fairing_length_m");
  v.fairing_mass = num(jv, "fairing_mass_kg");
  v.payload_mass = num(jv, "payload_mass_kg");
  for (const json& s : jv.at("stages")) {
    d3::StageSpec st;
    st.name = s.value("name", std::string());
    st.length = num(s, "length_m");
    st.dry_mass = num(s, "dry_mass_kg");
    st.prop_mass = num(s, "prop_mass_kg");
    st.thrust_vac = num(s, "thrust_vac_N");
    st.isp_vac = num(s, "isp_vac_s");
    st.isp_sl = num(s, "isp_sl_s");
    st.engine_section = num(s, "engine_section_m");
    v.stages.push_back(st);
  }
  if (v.stages.empty() || v.stages.size() > 3) throw std::invalid_argument("단은 1~3개여야 합니다");
  return v;
}

json events(const d4::PlanFlight& f) {
  return {{"t_vertical", f.t_vertical}, {"t_kick_end", f.t_kick_end}, {"t_hold_end", f.t_hold_end},
          {"t_sep1", f.t_sep1}, {"t_ign2", f.t_ign2}, {"t_fairing", f.t_fairing}, {"t_sep2", f.t_sep2},
          {"t_ign3", f.t_ign3}, {"t_cut1", f.t_cut1}, {"t_end", f.t_end}, {"t_q_max", f.t_q_max},
          {"q_max_pa", f.q_max}, {"alt_fairing_m", f.alt_fairing}, {"alt_sep1_m", f.alt_sep1}};
}
}  // namespace

int main(int argc, char** argv) {
  std::string in_path, out_dir, data_dir = FTS_DATA_DIR;
  double scan_lo = -1, scan_hi = -1;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--out" && i + 1 < argc) out_dir = argv[++i];
    else if (a == "--data" && i + 1 < argc) data_dir = argv[++i];
    else if (a == "--scan-lo" && i + 1 < argc) scan_lo = std::stod(argv[++i]);
    else if (a == "--scan-hi" && i + 1 < argc) scan_hi = std::stod(argv[++i]);
    else if (in_path.empty() && !a.empty() && a[0] != '-') in_path = a;
    else {
      std::cerr << "사용법: fts_validate_ascent <입력.json> --out <폴더> [--data <폴더>] [--scan-lo 도 --scan-hi 도]\n";
      return 2;
    }
  }
  if (in_path.empty() || out_dir.empty()) {
    std::cerr << "사용법: fts_validate_ascent <입력.json> --out <폴더> [--data <폴더>]\n";
    return 2;
  }
  try {
    std::ifstream in(in_path);
    if (!in) throw std::runtime_error("입력 파일을 열 수 없습니다: " + in_path);
    const json j = json::parse(in);
    const d3::VehicleSpec v = vehicle_from(obj(j, "vehicle"));
    const json site = obj(j, "site");
    const json date = obj(j, "date");
    const json sol = obj(j, "solar");
    const json tgt = obj(j, "target");

    d3::WorldConfig wc;
    wc.site.lat = num(site, "lat_deg") * kDeg;
    wc.site.lon = num(site, "lon_deg") * kDeg;
    wc.site.height = num(site, "height_m");
    wc.month = static_cast<int>(num(date, "month"));
    wc.day = static_cast<int>(num(date, "day"));
    wc.local_solar_hour = num(date, "local_solar_hour");
    wc.solar.f_min = wc.solar.f_max = num(sol, "f107");
    wc.solar.ap = num(sol, "ap");
    wc.gravity_file = fs::path(data_dir) / "gravity" / "EGM2008_120.gfc";
    const d3::World world(wc);
    const d4::WorldEnvironment env(world);

    d4::Target target;
    target.elliptic = true;
    target.h_p = num(tgt, "h_p_km") * 1e3;
    target.h_a = num(tgt, "h_a_km") * 1e3;
    target.inc = num(tgt, "inc_deg") * kDeg;

    d4::AscentSettings s = d4::product_settings();
    const bool diagnostic = scan_lo > 0 || scan_hi > 0;
    if (scan_lo > 0) s.search.scan_lo_deg = scan_lo;
    if (scan_hi > 0) s.search.scan_hi_deg = scan_hi;
    d4::PlanConfig pc = d4::baseline_plan_config(v, target, s);
    pc.guidance.stage_coast = num(j, "stage_coast_s");

    // launch-direction solution nearest to the reference azimuth
    const double az_ref = num(j, "azimuth_ref_deg");
    d4::PlanConfig pn = pc, ps = pc;
    pn.south = false;
    ps.south = true;
    const d4::LaunchInfo ln = d4::launch_info(pn, env), ls = d4::launch_info(ps, env);
    const bool south = std::abs(ls.psi / kDeg - az_ref) < std::abs(ln.psi / kDeg - az_ref);
    pc.south = south;

    const auto w0 = std::chrono::steady_clock::now();
    const d4::PlanResult pr = d4::plan_mission(pc, env, s.search);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();

    json out = {{"ok", pr.ok}, {"fail", pr.fail}, {"diagnostic_wider_scan", diagnostic},
                {"scan_lo_deg", s.search.scan_lo_deg}, {"scan_hi_deg", s.search.scan_hi_deg},
                {"south", south}, {"psi_north_deg", ln.psi / kDeg}, {"psi_south_deg", ls.psi / kDeg},
                {"theta_k_deg", pr.theta_k / kDeg}, {"psi_deg", pr.psi / kDeg},
                {"apogee_bias_m", pr.apogee_bias}, {"flights", pr.flights}, {"cpu_s", pr.cpu},
                {"wall_s", wall}};
    json scan = json::array();
    for (const auto& p : pr.scan) scan.push_back({{"theta_deg", p.theta_deg}, {"remaining", p.remaining}, {"ok", p.ok}, {"fail", p.fail}});
    out["scan"] = scan;
    out["best"] = {{"ok", pr.best.ok}, {"fail", pr.best.fail}, {"events", events(pr.best)},
                   {"mass_end_kg", pr.best.mass_end}, {"remaining_kg", pr.best.remaining},
                   {"r_end", {pr.best.r_end.x, pr.best.r_end.y, pr.best.r_end.z}},
                   {"v_end", {pr.best.v_end.x, pr.best.v_end.y, pr.best.v_end.z}}};

    fs::create_directories(out_dir);
    if (pr.best.t_end > 0) {
      // the best plan once more, with the state record
      d4::PlanConfig cb = pc;
      cb.psi = pr.psi;
      cb.theta_k = pr.theta_k;
      cb.guidance.apogee_bias = pr.apogee_bias;
      cb.record_table = true;
      cb.record_states = true;
      const d4::PlanFlight f = d4::fly_plan(cb, env);
      const bool same = std::memcmp(&f.r_end, &pr.best.r_end, sizeof(Vec3)) == 0 &&
                        std::memcmp(&f.v_end, &pr.best.v_end, sizeof(Vec3)) == 0 && f.t_end == pr.best.t_end;
      out["replay_identical"] = same;
      std::ofstream sf(fs::path(out_dir) / "states.csv", std::ios::binary);
      sf << "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg,stage,earth_angle_rad,alt_wgs84_m,mach,q_pa\n";
      char buf[512];
      for (const auto& st : f.states) {
        const AtmosphereState a = env.atmosphere(st.t, st.r);
        const Vec3 vair = st.v - cross(Vec3{0, 0, fts::c::OMEGA_EARTH}, st.r);
        const double sp = norm(vair);
        const double mach = a.sound_speed > 0 && a.rho > 0 ? sp / a.sound_speed : 0.0;
        std::snprintf(buf, sizeof buf, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.3f,%d,%.12f,%.3f,%.5f,%.3f\n", st.t,
                      st.r.x, st.r.y, st.r.z, st.v.x, st.v.y, st.v.z, st.mass, st.stage, env.earth_angle(st.t),
                      env.altitude(st.t, st.r), mach, 0.5 * a.rho * sp * sp);
        sf << buf;
      }
    }
    std::ofstream pf(fs::path(out_dir) / "plan.json", std::ios::binary);
    pf << out.dump(2) << '\n';
    std::cout << (pr.ok ? "계획 성공" : "계획 실패: " + pr.fail) << " (비행 " << pr.flights << "회, " << wall << " s)\n";
    return pr.ok ? 0 : 3;
  } catch (const std::exception& e) {
    std::cerr << "오류: " << e.what() << '\n';
    return 1;
  }
}
