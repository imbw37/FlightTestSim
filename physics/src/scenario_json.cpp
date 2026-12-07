#include "fts/scenario_json.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/time_frames.hpp"

namespace fts {
namespace {

[[noreturn]] void fail(const std::string& msg) { throw std::invalid_argument(msg); }

const nlohmann::json& section(const nlohmann::json& j, const char* name, bool required) {
  static const nlohmann::json empty = nlohmann::json::object();
  auto it = j.find(name);
  if (it == j.end()) {
    if (required) fail(std::string("필수 항목이 없습니다: ") + name);
    return empty;
  }
  if (!it->is_object()) fail(std::string("항목은 객체여야 합니다: ") + name);
  return *it;
}

double number(const nlohmann::json& o, const char* sec, const char* key, const double* def) {
  auto it = o.find(key);
  if (it == o.end()) {
    if (def) return *def;
    fail(std::string("필수 항목이 없습니다: ") + sec + "." + key);
  }
  if (!it->is_number()) fail(std::string("숫자여야 합니다: ") + sec + "." + key);
  return it->get<double>();
}

int integer(const nlohmann::json& o, const char* sec, const char* key, const int* def) {
  auto it = o.find(key);
  if (it == o.end()) {
    if (def) return *def;
    fail(std::string("필수 항목이 없습니다: ") + sec + "." + key);
  }
  if (!it->is_number_integer()) fail(std::string("정수여야 합니다: ") + sec + "." + key);
  return it->get<int>();
}

}  // namespace

OrbitScenario scenario_from_json(const nlohmann::json& j) {
  if (!j.is_object()) fail("시나리오는 JSON 객체여야 합니다");
  auto m = j.find("mode");
  if (m == j.end() || !m->is_string() || m->get<std::string>() != "satellite_only")
    fail("mode 는 \"satellite_only\" 여야 합니다");

  const auto& st = section(j, "start", true);
  const auto& orb = section(j, "orbit", true);
  const auto& sat = section(j, "satellite", true);
  const auto& env = section(j, "environment", false);
  const auto& num = section(j, "numerics", false);

  OrbitScenario sc;

  LaunchTime lt{integer(st, "start", "month", nullptr), integer(st, "start", "day", nullptr),
                number(st, "start", "local_solar_hour", nullptr), 0.0};

  double per = number(orb, "orbit", "perigee_alt_km", nullptr);
  double apo = number(orb, "orbit", "apogee_alt_km", nullptr);
  double inc = number(orb, "orbit", "inclination_deg", nullptr);
  double raan = number(orb, "orbit", "raan_deg", nullptr);
  double argp = number(orb, "orbit", "argp_deg", nullptr);
  double ma = number(orb, "orbit", "mean_anomaly_deg", nullptr);
  if (!(per >= 120.0)) fail("orbit.perigee_alt_km 는 120 이상이어야 합니다");
  if (!(apo >= per)) fail("orbit.apogee_alt_km 는 perigee_alt_km 이상이어야 합니다");
  if (!(inc >= 0.0 && inc <= 180.0)) fail("orbit.inclination_deg 는 0~180 이어야 합니다");

  const double def_srp = 0.013;
  double drag = number(sat, "satellite", "drag_bc_m2_per_kg", nullptr);
  double srp = number(sat, "satellite", "srp_bc_m2_per_kg", &def_srp);
  if (!(drag >= 0.0)) fail("satellite.drag_bc_m2_per_kg 는 0 이상이어야 합니다");
  if (!(srp >= 0.0)) fail("satellite.srp_bc_m2_per_kg 는 0 이상이어야 합니다");

  const double d70 = 70, d180 = 180, d0 = 0, d15 = 15, drtol = 1e-13, dmax = 7305;
  const int dgrav = 36;
  sc.solar.f_min = number(env, "environment", "f107_min", &d70);
  sc.solar.f_max = number(env, "environment", "f107_max", &d180);
  sc.solar.phase0 = number(env, "environment", "solar_phase0", &d0);
  sc.solar.ap = number(env, "environment", "ap", &d15);
  sc.gravity_degree = integer(num, "numerics", "gravity_degree", &dgrav);
  sc.rtol = number(num, "numerics", "rtol", &drtol);
  sc.max_days = number(num, "numerics", "max_days", &dmax);
  if (!std::isfinite(sc.solar.f_min) || !(sc.solar.f_min >= 50.0))
    fail("environment.f107_min 는 50 이상이어야 합니다");
  if (!std::isfinite(sc.solar.f_max) || !(sc.solar.f_max <= 400.0))
    fail("environment.f107_max 는 400 이하여야 합니다");
  if (!(sc.solar.f_min <= sc.solar.f_max))
    fail("environment.f107_min 는 environment.f107_max 이하여야 합니다 (50 ≤ f107_min ≤ f107_max ≤ 400)");
  if (!std::isfinite(sc.solar.ap) || !(sc.solar.ap >= 0.0 && sc.solar.ap <= 400.0))
    fail("environment.ap 는 0~400 이어야 합니다");
  if (!std::isfinite(sc.solar.phase0) || !(sc.solar.phase0 >= 0.0 && sc.solar.phase0 < 1.0))
    fail("environment.solar_phase0 는 0 이상 1 미만이어야 합니다");
  if (sc.gravity_degree < 2 || sc.gravity_degree > 120)
    fail("numerics.gravity_degree 는 2~120 이어야 합니다");
  if (!(sc.rtol >= 1e-15 && sc.rtol <= 1e-6)) fail("numerics.rtol 는 1e-15~1e-6 이어야 합니다");
  if (!(sc.max_days > 0.0 && sc.max_days <= 7305.0))
    fail("numerics.max_days 는 0 초과 7305 이하여야 합니다");

  sc.epoch = make_world_epoch(lt);  // throws naming month/day/hour
  sc.sat = SatelliteParams{drag, srp};

  double a = c::WGS84_A + 0.5 * (per + apo) * 1e3;
  double e = (apo - per) * 1e3 / (2.0 * a);
  Elements el{a, e, inc * c::DEG, raan * c::DEG, argp * c::DEG, ma * c::DEG};
  sc.initial = elements_to_rv(el, c::GM_EARTH);
  return sc;
}

nlohmann::json example_scenario_json() {
  return nlohmann::json::parse(R"({"mode":"satellite_only",
 "start":{"month":3,"day":21,"local_solar_hour":12.0},
 "orbit":{"perigee_alt_km":600,"apogee_alt_km":600,"inclination_deg":51.6,"raan_deg":0,"argp_deg":0,"mean_anomaly_deg":0},
 "satellite":{"drag_bc_m2_per_kg":0.022,"srp_bc_m2_per_kg":0.013},
 "environment":{"f107_min":70,"f107_max":180,"solar_phase0":0.0,"ap":15},
 "numerics":{"gravity_degree":36,"rtol":1e-13,"max_days":7305}})");
}

}  // namespace fts
